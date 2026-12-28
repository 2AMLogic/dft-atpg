//! Reads the STIL that [`Stil`] writes with a reader of its own and checks
//! what the reader recovers against the patterns, the chain map and the
//! simulators.
//!
//! Provenance: original construction. The reader is written here from the
//! [IEEE working group grammar][bnf] and [clarifications][clarifications] for
//! the exercised subset. It resolves groups, scan structures, waveform
//! tables, call substitutions and pattern blocks from the text alone. Every
//! fixture is an original construction: [`weave`] is wired by hand from the equations in
//! its doc comment, and its expected responses are the good values of
//! [`FaultSimulator`], [`TransitionSimulator`] and [`LaunchOnShiftSimulator`]
//! on its own patterns, as the Icarus oracles take them, with a few masked
//! by hand. The STIL baseline of `fixtures/` was captured on the build base,
//! as its `README.md` records. Nothing here runs an external tool.
//!
//! [bnf]: https://grouper.ieee.org/groups/1450/dot0/bnf.pdf
//! [clarifications]: https://grouper.ieee.org/groups/1450/dot0/1450_clarifications.pdf
//!
//! # What is checked
//!
//! - [`the_reader_recovers_every_pattern_from_the_document`] runs the
//!   document, replays every shift through a shift register per chain, and
//!   compares what was driven, compared and clocked with the patterns: the
//!   capture mode, every load and input bit, every expected output and
//!   scan response including the masks, the pattern order, the scan enable
//!   at every edge, the number of functional edges, where the outputs are
//!   sampled, and that the launch-to-capture interval is shorter than the
//!   shift period. The batch launches on shift, on capture and captures
//!   once, in one document.
//! - [`the_decoded_stimuli_detect_the_faults_of_the_originals`] replays
//!   the decoded stimuli and the original stimuli through the simulators,
//!   compares the exact detections, and then checks the decoded expected
//!   values against the good circuit, masks apart.
//! - [`a_launch_on_shift_is_written_as_the_bench_replays_it`] runs the
//!   Verilog bench of the same batch as its text reads, edge by edge and
//!   comparison by comparison, and holds the document to it: the load of
//!   a launch on shift, pushed-out bits and short-chain padding included,
//!   the inputs at every edge, the timing of its launch and capture edges,
//!   and the responses of every pattern in the shift after it.
//!   [`a_launch_whose_scan_enable_falls_a_shift_cycle_early_differs_from_the_bench`]
//!   moves one launch a cycle earlier in the text and shows the same
//!   comparison finding the timing.
//! - [`stuck_at_and_launch_on_capture_patterns_keep_their_bytes`] holds
//!   the document of a batch with no launch on shift to the bytes captured
//!   on the build base, in `fixtures/`.

use std::collections::HashMap;

use dft_atpg::export::{
    launch_on_shift, Capture, Expect, Pattern as ScanTest, PatternError, Stil, StilError, Testbench,
};
use dft_atpg::fault::{GateKind, NetId, Netlist, ScanCellId, StuckAtFault, TransitionFault};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched, SCAN_EN, SCAN_IN, SCAN_OUT};
use dft_atpg::sim::{
    FaultSimulator, LaunchOnShiftSimulator, Pattern, ShiftPattern, TransitionSimulator, Tri,
};

use Expect::{DontCare, One, Zero};

// --- The reader -------------------------------------------------------------

/// One lexical token: a bare word, a quoted string with its quote, or a punctuation mark.
#[derive(Clone, Debug, PartialEq)]
enum Token {
    Word(String),
    Quoted(String, char),
    Punct(char),
}

impl Token {
    /// Returns the text of a word or of a quoted string.
    fn text(&self) -> &str {
        match self {
            Token::Word(text) | Token::Quoted(text, _) => text,
            Token::Punct(punct) => panic!("`{punct}` is not a name"),
        }
    }
}

/// Splits `text` into tokens: `//` starts a comment, a quote starts a
/// string that runs to the same quote, and the punctuation of the language
/// stands alone.
fn tokenize(text: &str) -> Vec<Token> {
    const PUNCTUATION: [char; 8] = ['{', '}', ';', '=', '(', ')', ',', '+'];
    let mut tokens = Vec::new();
    let mut chars = text.chars().peekable();
    while let Some(character) = chars.next() {
        match character {
            _ if character.is_whitespace() => {}
            '/' if chars.peek() == Some(&'/') => {
                for comment in chars.by_ref() {
                    if comment == '\n' {
                        break;
                    }
                }
            }
            _ if PUNCTUATION.contains(&character) => tokens.push(Token::Punct(character)),
            quote @ ('"' | '\'') => {
                let mut string = String::new();
                let mut nested = false;
                loop {
                    let inner = chars.next().expect("a closing quote");
                    if inner == quote && !nested {
                        break;
                    }
                    if quote == '\'' && inner == '"' {
                        nested = !nested;
                    }
                    string.push(inner);
                }
                tokens.push(Token::Quoted(string, quote));
            }
            _ => {
                let mut word = String::new();
                word.push(character);
                while let Some(&next) = chars.peek() {
                    if next.is_whitespace()
                        || PUNCTUATION.contains(&next)
                        || next == '"'
                        || next == '\''
                    {
                        break;
                    }
                    word.push(next);
                    chars.next();
                }
                tokens.push(Token::Word(word));
            }
        }
    }
    tokens
}

/// One statement: its words, and the block that follows them, if any.
#[derive(Clone, Debug)]
struct Statement {
    words: Vec<Token>,
    block: Option<Vec<Statement>>,
}

impl Statement {
    /// Returns the first word, compared without regard to case.
    fn keyword(&self) -> String {
        self.words
            .first()
            .map(|token| token.text().to_ascii_lowercase())
            .expect("a statement has a word")
    }

    /// Returns the `n`th word of the statement.
    fn word(&self, n: usize) -> &str {
        self.words
            .get(n)
            .map(Token::text)
            .expect("the statement has that word")
    }

    /// Returns the signal reference and waveform characters of an assignment.
    fn waveform_data(&self) -> (&str, String) {
        let [reference, Token::Punct('='), data @ ..] = self.words.as_slice() else {
            panic!("invalid waveform assignment: {:?}", self.words);
        };
        assert!(!data.is_empty());
        let value: String = data
            .iter()
            .map(|token| match token {
                Token::Word(chars) => chars.as_str(),
                other => panic!("invalid waveform token: {other:?}"),
            })
            .collect();
        (reference.text(), value)
    }
}

/// Parses `tokens` from `position` into statements until the end, or
/// until a closing brace, which is consumed.
fn parse(tokens: &[Token], position: &mut usize, closing: bool) -> Vec<Statement> {
    let mut statements = Vec::new();
    while *position < tokens.len() {
        if tokens[*position] == Token::Punct('}') {
            assert!(closing, "a closing brace without a block to close");
            *position += 1;
            return statements;
        }
        let mut words = Vec::new();
        while *position < tokens.len()
            && !matches!(
                tokens[*position],
                Token::Punct('{') | Token::Punct(';') | Token::Punct('}')
            )
        {
            words.push(tokens[*position].clone());
            *position += 1;
        }
        assert!(!words.is_empty(), "a statement needs a head");
        let block = if tokens.get(*position) == Some(&Token::Punct('{')) {
            *position += 1;
            Some(parse(tokens, position, true))
        } else {
            assert_eq!(
                tokens.get(*position),
                Some(&Token::Punct(';')),
                "missing semicolon after {words:?}"
            );
            *position += 1;
            None
        };
        statements.push(Statement { words, block });
    }
    assert!(!closing, "a block without its closing brace");
    statements
}

/// One declared signal: `scan_in[0]` is a signal of its own.
#[derive(Clone, Debug, PartialEq)]
struct Signal {
    name: String,
    kind: String,
}

/// One scan chain of the `ScanStructures` block.
#[derive(Clone, Debug, PartialEq)]
struct Chain {
    length: usize,
    scan_in: String,
    scan_out: String,
    clock: String,
}

/// One waveform: the character that selects it and its events in ps.
#[derive(Clone, Debug, PartialEq)]
struct Waveform {
    selector: char,
    events: Vec<(i64, String)>,
}

/// One `WaveformTable`.
#[derive(Clone, Debug, PartialEq)]
struct Table {
    name: String,
    period: i64,
    /// Per owner, a signal or a group: its waveforms.
    waveforms: Vec<(String, Vec<Waveform>)>,
}

/// One named procedure with a body.
#[derive(Clone, Debug)]
struct Procedure {
    name: String,
    body: Vec<Statement>,
}

/// The document as the reader resolves its blocks.
#[derive(Debug)]
struct Document {
    version: String,
    signals: Vec<Signal>,
    groups: Vec<(String, Vec<String>)>,
    chains: Vec<Chain>,
    tables: Vec<Table>,
    burst: String,
    burst_patterns: Vec<String>,
    timing_domain: String,
    selected_timing: String,
    scan_domain: String,
    selected_scan: String,
    called_burst: String,
    procedures: Vec<Procedure>,
    patterns: Vec<(String, Vec<Statement>)>,
    /// The blocks of the document by keyword, in order.
    block_order: Vec<String>,
}

const PS_PER_NS: i64 = 1_000;

/// Returns the time a quoted time expression names, in ps.
fn picoseconds(text: &str) -> i64 {
    let split = text
        .find(|c: char| c.is_ascii_alphabetic())
        .unwrap_or(text.len());
    let (number, unit) = text.split_at(split);
    let number: i64 = number.parse().expect("a number of time units");
    match unit {
        "s" => number * 1_000_000_000 * PS_PER_NS,
        "ms" => number * 1_000_000 * PS_PER_NS,
        "us" => number * 1_000 * PS_PER_NS,
        "ns" => number * PS_PER_NS,
        "ps" => number,
        other => panic!("`{other}` is not a time unit"),
    }
}

/// Reads a signal-group expression of the form member + member + ...
fn read_group(statement: &Statement) -> (String, Vec<String>) {
    let [name, Token::Punct('='), Token::Quoted(expression, '\'')] = statement.words.as_slice()
    else {
        panic!("invalid signal group: {:?}", statement.words);
    };
    let tokens = tokenize(expression);
    let mut members = Vec::new();
    for (index, token) in tokens.iter().enumerate() {
        if index % 2 == 0 {
            members.push(token.text().to_owned());
        } else {
            assert_eq!(*token, Token::Punct('+'), "expected + in {expression}");
        }
    }
    assert_eq!(
        tokens.len() % 2,
        1,
        "expected a final member in {expression}"
    );
    (name.text().to_owned(), members)
}

/// Reads `text` as a STIL document of the subset the exporter writes.
fn read(text: &str) -> Document {
    let tokens = tokenize(text);
    let mut position = 0;
    let top = parse(&tokens, &mut position, false);
    let mut document = Document {
        version: String::new(),
        signals: Vec::new(),
        groups: Vec::new(),
        chains: Vec::new(),
        tables: Vec::new(),
        burst: String::new(),
        burst_patterns: Vec::new(),
        timing_domain: String::new(),
        selected_timing: String::new(),
        scan_domain: String::new(),
        selected_scan: String::new(),
        called_burst: String::new(),
        procedures: Vec::new(),
        patterns: Vec::new(),
        block_order: Vec::new(),
    };
    for block in &top {
        let keyword = block.keyword();
        document.block_order.push(keyword.clone());
        let body = || block.block.as_ref().expect("a block has a body");
        match keyword.as_str() {
            "stil" => document.version = block.word(1).to_owned(),
            "header" => {}
            "signals" => {
                for signal in body() {
                    assert_eq!(signal.words.len(), 2, "{:?}", signal.words);
                    document.signals.push(Signal {
                        name: signal.word(0).to_owned(),
                        kind: signal.word(1).to_owned(),
                    });
                }
            }
            "signalgroups" => document.groups.extend(body().iter().map(read_group)),
            "scanstructures" => {
                document.scan_domain = block.word(1).to_owned();
                for scan_chain in body() {
                    assert_eq!(scan_chain.keyword(), "scanchain");
                    let mut chain = Chain {
                        length: 0,
                        scan_in: String::new(),
                        scan_out: String::new(),
                        clock: String::new(),
                    };
                    for attribute in scan_chain.block.as_ref().expect("a chain has a body") {
                        let value = attribute.word(1).to_owned();
                        match attribute.keyword().as_str() {
                            "scanlength" => chain.length = value.parse().expect("a length"),
                            "scanin" => chain.scan_in = value,
                            "scanout" => chain.scan_out = value,
                            "scanmasterclock" => chain.clock = value,
                            other => panic!("`{other}` is not a chain attribute"),
                        }
                    }
                    document.chains.push(chain);
                }
            }
            "timing" => {
                document.timing_domain = block.word(1).to_owned();
                for table in body() {
                    assert_eq!(table.keyword(), "waveformtable");
                    let mut parsed = Table {
                        name: table.word(1).to_owned(),
                        period: 0,
                        waveforms: Vec::new(),
                    };
                    for statement in table.block.as_ref().expect("a table has a body") {
                        match statement.keyword().as_str() {
                            "period" => parsed.period = picoseconds(statement.word(1)),
                            "waveforms" => {
                                for owner in statement.block.as_ref().expect("a Waveforms block") {
                                    let mut entries: Vec<Waveform> = Vec::new();
                                    for entry in
                                        owner.block.as_ref().expect("a signal has waveforms")
                                    {
                                        let [Token::Word(selector)] = entry.words.as_slice() else {
                                            panic!("a waveform character heads a block");
                                        };
                                        assert_eq!(selector.len(), 1);
                                        let events =
                                            entry.block.as_ref().expect("a waveform event block");
                                        let waveform = Waveform {
                                            selector: selector.chars().next().unwrap(),
                                            events: events.iter().map(|event| {
                                                let [Token::Quoted(time, '\''), Token::Word(event)] = event.words.as_slice() else {
                                                    panic!("an event has a quoted time and an event character");
                                                };
                                                assert!(matches!(event.as_str(), "D" | "U" | "l" | "h" | "X"));
                                                (picoseconds(time), event.clone())
                                            }).collect(),
                                        };
                                        entries.push(waveform);
                                    }
                                    parsed.waveforms.push((owner.word(0).to_owned(), entries));
                                }
                            }
                            other => panic!("`{other}` is not a statement of a WaveformTable"),
                        }
                    }
                    document.tables.push(parsed);
                }
            }
            "patternburst" => {
                document.burst = block.word(1).to_owned();
                for item in body() {
                    match item.keyword().as_str() {
                        "scanstructures" => document.selected_scan = item.word(1).to_owned(),
                        "patlist" => {
                            for pattern in item.block.as_ref().expect("a PatList has a body") {
                                let [Token::Quoted(name, '"')] = pattern.words.as_slice() else {
                                    panic!("one quoted pattern name per PatList statement");
                                };
                                document.burst_patterns.push(name.clone());
                            }
                        }
                        other => panic!("invalid PatternBurst statement {other}"),
                    }
                }
            }
            "patternexec" => {
                for statement in body() {
                    match statement.keyword().as_str() {
                        "timing" => document.selected_timing = statement.word(1).to_owned(),
                        "patternburst" => document.called_burst = statement.word(1).to_owned(),
                        other => panic!("`{other}` is not a PatternExec statement"),
                    }
                }
            }
            "procedures" => {
                for procedure in body() {
                    let [Token::Quoted(name, '"')] = procedure.words.as_slice() else {
                        panic!("a procedure header contains only its name");
                    };
                    document.procedures.push(Procedure {
                        name: name.clone(),
                        body: procedure.block.clone().expect("a procedure has a body"),
                    });
                }
            }
            "pattern" => document.patterns.push((
                block.word(1).to_owned(),
                block.block.clone().expect("a pattern has a body"),
            )),
            other => panic!("`{other}` is not a block of the subset"),
        }
    }
    document
}

impl Document {
    /// Returns the signals a single name or group refers to.
    fn resolve(&self, reference: &str) -> Vec<String> {
        if let Some((_, members)) = self.groups.iter().find(|(name, _)| name == reference) {
            return members.clone();
        }
        assert!(
            self.signals.iter().any(|s| s.name == reference),
            "no signal {reference}"
        );
        vec![reference.to_owned()]
    }

    /// Returns the waveforms of `signal` in the table called `table`,
    /// which exactly one owner of the table defines.
    fn waveforms(&self, table: &str, signal: &str) -> &[Waveform] {
        let table = self
            .tables
            .iter()
            .find(|t| t.name == table)
            .expect("a WaveformTable");
        let owners: Vec<&Vec<Waveform>> = table
            .waveforms
            .iter()
            .filter(|(owner, _)| self.resolve(owner).iter().any(|s| s == signal))
            .map(|(_, waveforms)| waveforms)
            .collect();
        assert_eq!(
            owners.len(),
            1,
            "{signal} has {} owners in {}",
            owners.len(),
            table.name
        );
        owners[0]
    }
}

/// One vector as run: its table, start time and timed events in ps.
#[derive(Clone, Debug)]
struct Vector {
    table: String,
    start: i64,
    events: Vec<(String, i64, String)>,
}

/// Executes vectors with the current table and waveform assignments.
/// A Call uses a fresh scope for both, with data bound by signal reference.
fn execute(
    document: &Document,
    statements: &[Statement],
    mut bindings: HashMap<&str, String>,
    time: &mut i64,
    vectors: &mut Vec<Vector>,
) {
    let mut table = "";
    let mut characters = HashMap::new();
    for statement in statements {
        match statement.keyword().as_str() {
            "w" => table = statement.word(1),
            "v" => {
                let first = characters.is_empty();
                let mut assigned = HashMap::new();
                for item in statement.block.as_ref().expect("a vector has a body") {
                    let (reference, mut value) = item.waveform_data();
                    let signals = document.resolve(reference);
                    assert_eq!(
                        value.chars().count(),
                        signals.len(),
                        "{reference} = {value}"
                    );
                    if value.chars().all(|c| c == '#') {
                        value = bindings
                            .remove(reference)
                            .expect("a Call assignment for each # group");
                        assert_eq!(
                            value.chars().count(),
                            signals.len(),
                            "{reference} = {value}"
                        );
                    }
                    assert!(
                        !value.contains('#'),
                        "unresolved placeholder in {reference}"
                    );
                    for (signal, character) in signals.into_iter().zip(value.chars()) {
                        assert!(
                            assigned.insert(signal, character).is_none(),
                            "one assignment per signal"
                        );
                    }
                }
                if first {
                    assert_eq!(
                        assigned.len(),
                        document.signals.len(),
                        "the first vector initializes every signal"
                    );
                }
                characters.extend(assigned);
                let period = document
                    .tables
                    .iter()
                    .find(|t| t.name == table)
                    .expect("select a WaveformTable before the first vector")
                    .period;
                let mut events = Vec::new();
                for (signal, character) in &characters {
                    let waveform = document
                        .waveforms(table, signal)
                        .iter()
                        .find(|w| w.selector == *character)
                        .unwrap_or_else(|| {
                            panic!("no waveform {character} for {signal} in {table}")
                        });
                    for (offset, event) in &waveform.events {
                        assert!((0..period).contains(offset), "event outside its period");
                        events.push((signal.clone(), *time + offset, event.clone()));
                    }
                }
                vectors.push(Vector {
                    table: table.to_owned(),
                    start: *time,
                    events,
                });
                *time += period;
            }
            "call" => {
                assert_eq!(
                    statement.words.len(),
                    2,
                    "Call followed by a procedure name"
                );
                let procedure = document
                    .procedures
                    .iter()
                    .find(|p| p.name == statement.word(1))
                    .expect("a procedure");
                let mut arguments = HashMap::new();
                for item in statement.block.iter().flatten() {
                    let (name, data) = item.waveform_data();
                    assert!(
                        arguments.insert(name, data).is_none(),
                        "duplicate Call assignment"
                    );
                }
                execute(document, &procedure.body, arguments, time, vectors);
            }
            other => panic!("invalid pattern statement {other}"),
        }
    }
    assert!(bindings.is_empty(), "unused Call data: {bindings:?}");
}

/// Runs the document, pattern by pattern as its burst lists them, and
/// returns the vectors in the order they run.
fn run(document: &Document) -> Vec<Vector> {
    let blocks: HashMap<&str, &Vec<Statement>> = document
        .patterns
        .iter()
        .map(|(name, body)| (name.as_str(), body))
        .collect();
    assert_eq!(
        blocks.len(),
        document.patterns.len(),
        "pattern names are unique"
    );
    assert_eq!(
        document.burst, document.called_burst,
        "the exec calls the burst"
    );
    let mut time = 0;
    let mut vectors = Vec::new();
    for name in &document.burst_patterns {
        let block = blocks
            .get(name.as_str())
            .expect("the burst names a pattern");
        execute(document, block, HashMap::new(), &mut time, &mut vectors);
    }
    vectors
}

/// Returns the value driven on `signal` at `time`: that of the last drive
/// event at or before it.
fn driven_at(vectors: &[Vector], signal: &str, time: i64) -> Option<bool> {
    vectors
        .iter()
        .flat_map(|vector| vector.events.iter())
        .filter(|(s, at, event)| s == signal && *at <= time && (event == "D" || event == "U"))
        .max_by_key(|(_, at, _)| *at)
        .map(|(_, _, event)| event == "U")
}

/// A compare window the document opens on a signal.
#[derive(Clone, Debug, PartialEq)]
struct Window {
    signal: String,
    open: i64,
    close: i64,
    value: bool,
    vector: usize,
}

/// Returns the windows opened by l/h and closed by X.
fn windows(vectors: &[Vector]) -> Vec<Window> {
    let mut found = Vec::new();
    for (index, vector) in vectors.iter().enumerate() {
        let mut active = HashMap::new();
        for (signal, time, event) in &vector.events {
            match event.as_str() {
                "l" | "h" => assert!(active.insert(signal, (*time, event == "h")).is_none()),
                "X" => {
                    if let Some((open, value)) = active.remove(signal) {
                        assert!(open < *time);
                        found.push(Window {
                            signal: signal.clone(),
                            open,
                            close: *time,
                            value,
                            vector: index,
                        });
                    }
                }
                _ => {}
            }
        }
        assert!(
            active.is_empty(),
            "a compare window must close within its vector"
        );
    }
    found
}

/// A rising edge of the clock.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Edge {
    time: i64,
    vector: usize,
}

/// Returns the rising edges of `clock` among `vectors`, in time order.
fn edges(vectors: &[Vector], clock: &str) -> Vec<Edge> {
    let mut edges = Vec::new();
    let mut high = false;
    for (index, vector) in vectors.iter().enumerate() {
        for (signal, time, event) in &vector.events {
            if signal == clock {
                let next = match event.as_str() {
                    "D" => false,
                    "U" => true,
                    other => panic!("invalid clock event {other}"),
                };
                if next && !high {
                    edges.push(Edge {
                        time: *time,
                        vector: index,
                    });
                }
                high = next;
            }
        }
    }
    edges
}

/// Splits `edges` into the maximal runs of consecutive edges whose scan
/// enable is `enable`, and returns the runs of those equal to `wanted`.
fn runs(edges: &[Edge], enable: &[bool], wanted: bool) -> Vec<Vec<Edge>> {
    let mut runs: Vec<Vec<Edge>> = Vec::new();
    for (edge, &enable) in edges.iter().zip(enable) {
        if enable == wanted {
            match runs.last_mut() {
                Some(run)
                    if run
                        .last()
                        .is_some_and(|last| last.vector + 1 >= edge.vector) =>
                {
                    run.push(*edge)
                }
                _ => runs.push(vec![*edge]),
            }
        }
    }
    runs
}

/// Returns the time of the first `event` on `signal` after `from`.
fn first_drive_after(vectors: &[Vector], signal: &str, event: &str, from: i64) -> Option<i64> {
    vectors
        .iter()
        .flat_map(|vector| &vector.events)
        .filter(|(s, at, e)| s == signal && e == event && *at > from)
        .map(|(_, at, _)| *at)
        .min()
}

// --- The bench, as its text runs ---------------------------------------------

/// One rising edge of the clock in the bench, with what the bench drives
/// at it.
#[derive(Clone, Debug)]
struct ReplayEdge {
    time: i64,
    /// The pattern the edge belongs to, numbered as the bench numbers them.
    pattern: usize,
    /// Whether the edge is in the unload of its pattern.
    unloading: bool,
    enable: bool,
    /// What `scan_in` carries, chain 0 first.
    scan_in: Vec<bool>,
    /// What the other driven ports of the design carry, each by the name
    /// the STIL document gives its port: an `inout` port by its driven bit.
    ports: Vec<(String, bool)>,
}

/// One comparison of the bench: `signal` must show `expected` at `time`.
#[derive(Clone, Debug)]
struct ReplayCompare {
    time: i64,
    pattern: usize,
    /// The unload cycle of its pattern the comparison is in, if it is in one.
    unload: Option<usize>,
    signal: String,
    expected: bool,
}

/// What the bench does, read from its text: every rising edge of its
/// clock, every comparison it makes and every change of its scan enable.
#[derive(Debug)]
struct Replay {
    edges: Vec<ReplayEdge>,
    compares: Vec<ReplayCompare>,
    enables: Vec<(i64, bool)>,
}

/// The `initial` block of a bench while its statements run one by one.
struct Runner<'a> {
    /// The bench nets behind `clk`, `scan_en` and `scan_in`.
    clock: &'a str,
    enable: &'a str,
    scan_in: &'a str,
    /// The ports of the design, each by the bench net it is connected to.
    ports: &'a [(&'a str, &'a str)],
    /// The register that drives each `inout` port, by the net of the port.
    drives: &'a [(&'a str, &'a str)],
    /// The name and the statements of the pulse task.
    pulse: &'a str,
    task: &'a [&'a str],
    time: i64,
    high: bool,
    pattern: usize,
    cycle: Option<usize>,
    skipping: bool,
    values: HashMap<&'a str, Vec<bool>>,
    replay: Replay,
}

impl<'a> Runner<'a> {
    /// Returns the bit a bench net carries, through the register that
    /// drives an `inout` port.
    fn bit(&self, net: &str) -> Option<bool> {
        let bits = self.values.get(net).or_else(|| {
            self.drives
                .iter()
                .find(|(wire, _)| *wire == net)
                .and_then(|(_, drive)| self.values.get(*drive))
        })?;
        assert_eq!(bits.len(), 1, "{net} is a scalar");
        Some(bits[0])
    }

    /// Records the rising edge of the clock that begins now.
    fn edge(&mut self) {
        let scan_in = &self.values[self.scan_in];
        let width = scan_in.len();
        let ports = self
            .ports
            .iter()
            .filter(|(_, port)| !matches!(*port, "clk" | SCAN_EN | SCAN_IN | SCAN_OUT))
            .filter_map(|(net, port)| self.bit(net).map(|bit| ((*port).to_owned(), bit)))
            .collect();
        self.replay.edges.push(ReplayEdge {
            time: self.time,
            pattern: self.pattern,
            unloading: self.cycle.is_some(),
            enable: self.bit(self.enable).expect("the bench drives scan_en"),
            scan_in: (0..width).map(|chain| scan_in[width - 1 - chain]).collect(),
            ports,
        });
    }

    /// Assigns `bits` to the bench net `net`, and records the clock edge
    /// or the change of scan enable that follows.
    fn assign(&mut self, net: &'a str, bits: Vec<bool>) {
        self.values.insert(net, bits.clone());
        if net == self.clock {
            if bits[0] && !self.high {
                self.edge();
            }
            self.high = bits[0];
        }
        if net == self.enable
            && self
                .replay
                .enables
                .last()
                .is_none_or(|(_, value)| *value != bits[0])
        {
            self.replay.enables.push((self.time, bits[0]));
        }
    }

    /// Runs one statement of the block.
    fn step(&mut self, line: &'a str) {
        let line = line.trim();
        if self.skipping {
            self.skipping = line != "end";
            return;
        }
        if let Some(rest) = line.strip_prefix("// Pattern ") {
            let (index, _) = rest.split_once(' ').expect("a pattern number");
            self.pattern = index.parse().expect("a pattern number");
            self.cycle = None;
            return;
        }
        if let Some(rest) = line.strip_prefix("// Unload cycle ") {
            let (index, _) = rest.split_once(' ').expect("a cycle number");
            self.cycle = Some(index.parse().expect("a cycle number"));
            return;
        }
        if line.starts_with("//") || line.starts_with('$') {
            return;
        }
        if let Some(delay) = line
            .strip_prefix('#')
            .and_then(|rest| rest.strip_suffix(';'))
        {
            self.time += delay.parse::<i64>().expect("a delay") * PS_PER_NS;
        } else if let Some((net, literal)) = line.split_once(" = ") {
            let bits = literal
                .strip_suffix(';')
                .expect("an assignment ends with a semicolon")
                .split('\'')
                .nth(1)
                .and_then(|literal| literal.strip_prefix('b'))
                .expect("a binary literal")
                .chars()
                .map(|character| match character {
                    '0' => false,
                    '1' => true,
                    other => panic!("`{other}` is not a bit"),
                })
                .collect();
            self.assign(net, bits);
        } else if line == format!("{};", self.pulse) {
            for line in self.task {
                self.step(line);
            }
        } else if let Some(rest) = line.strip_prefix("if (") {
            // One comparison, then the block that stops the bench, which
            // is skipped.
            let (signal, literal) = rest.split_once(" !== 1'b").expect("a comparison");
            let (net, bit) = signal
                .split_once('[')
                .map_or((signal, None), |(net, bit)| (net, Some(bit)));
            let port = self
                .ports
                .iter()
                .find(|(other, _)| *other == net)
                .map(|(_, port)| *port)
                .expect("the compared net is a port of the design");
            let signal = match bit {
                Some(bit) => format!("{port}[{bit}"),
                None => port.to_owned(),
            };
            let expected = literal.strip_suffix(") begin").expect("a block follows");
            self.replay.compares.push(ReplayCompare {
                time: self.time,
                pattern: self.pattern,
                unload: self.cycle,
                signal,
                expected: matches!(expected, "1"),
            });
            self.skipping = true;
        }
    }
}

/// Runs the `initial` block of the bench `verilog` as its statements read:
/// its delays, its assignments and its pulse task, as far as its clock
/// edges, its scan enable, its drives and its comparisons go. A signal is
/// named as the STIL document names it.
fn replay(verilog: &str) -> Replay {
    let trimmed: Vec<&str> = verilog.lines().map(str::trim).collect();
    let ports: Vec<(&str, &str)> = trimmed
        .iter()
        .filter_map(|line| {
            let line = line.strip_prefix('.')?;
            let line = line.strip_suffix(',').unwrap_or(line);
            let (port, net) = line.split_once('(')?;
            Some((net.trim_end_matches(')'), port))
        })
        .collect();
    let drives: Vec<(&str, &str)> = trimmed
        .iter()
        .filter_map(|line| {
            let line = line.strip_prefix("assign ")?;
            let (wire, drive) = line.split_once(" = ")?;
            Some((wire, drive.trim_end_matches(';')))
        })
        .collect();
    let net = |port: &str| {
        ports
            .iter()
            .find(|(_, other)| *other == port)
            .map(|(net, _)| *net)
            .unwrap_or_else(|| panic!("the bench connects {port}"))
    };
    let task = trimmed
        .iter()
        .position(|line| line.starts_with("task "))
        .expect("the bench declares a pulse task");
    let pulse = trimmed[task]
        .strip_prefix("task ")
        .and_then(|rest| rest.split(';').next())
        .expect("the task is named");
    let task: Vec<&str> = trimmed[task + 1..]
        .iter()
        .take_while(|line| **line != "endtask")
        .copied()
        .collect();
    let initial = trimmed
        .iter()
        .position(|line| *line == "initial begin")
        .expect("the bench has an initial block");
    let block: Vec<&str> = trimmed[initial + 1..]
        .iter()
        .take_while(|line| **line != "endmodule")
        .copied()
        .collect();
    let mut runner = Runner {
        clock: net("clk"),
        enable: net(SCAN_EN),
        scan_in: net(SCAN_IN),
        ports: &ports,
        drives: &drives,
        pulse,
        task: &task,
        time: 0,
        high: false,
        pattern: 0,
        cycle: None,
        skipping: false,
        values: HashMap::new(),
        replay: Replay {
            edges: Vec::new(),
            compares: Vec::new(),
            enables: Vec::new(),
        },
    };
    for line in block {
        runner.step(line);
    }
    runner.replay
}

// --- The fixtures -----------------------------------------------------------

fn input(builder: &mut DesignBuilder, name: &str) -> NetId {
    let net = builder.net(name);
    builder.add_primary_input(net);
    net
}

fn gate(builder: &mut DesignBuilder, name: &str, kind: GateKind, inputs: &[NetId]) -> NetId {
    let net = builder.net(name);
    builder.add_gate(kind, net, inputs);
    net
}

fn build(builder: DesignBuilder) -> Design {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

fn stitch(design: &Design, chains: usize) -> Stitched {
    design
        .stitch(chains)
        .unwrap_or_else(|diagnostics| panic!("a valid design was rejected: {diagnostics:?}"))
}

/// Five flip-flops `a` to `e` behind decode logic, with the primary
/// inputs `clk`, `p`, `q` and `io`, where `io` is also a primary output,
/// and the primary outputs `y` and `z`. No flip-flop has a reset.
///
/// Provenance: original construction. `a' = p XOR a`, `b' = a q`,
/// `c' = b XOR io`, `d' = (c + q)'`, `e' = (d XOR e)'`, `t = (c + e) p`,
/// `y = t XOR a` and `z = (d q)'`. Stitched with two chains, chain 0 is
/// `a b c` and chain 1 is `d e`, of lengths 3 and 2.
fn weave() -> Design {
    let mut builder = DesignBuilder::new("weave");
    let clk = input(&mut builder, "clk");
    let p = input(&mut builder, "p");
    let q = input(&mut builder, "q");
    let io = input(&mut builder, "io");
    let (a, b, c, d, e) = (
        builder.net("a"),
        builder.net("b"),
        builder.net("c"),
        builder.net("d"),
        builder.net("e"),
    );
    let da = gate(&mut builder, "da", GateKind::Xor, &[p, a]);
    let db = gate(&mut builder, "db", GateKind::And, &[a, q]);
    let dc = gate(&mut builder, "dc", GateKind::Xor, &[b, io]);
    let dd = gate(&mut builder, "dd", GateKind::Nor, &[c, q]);
    let de = gate(&mut builder, "de", GateKind::Xnor, &[d, e]);
    let t = gate(&mut builder, "t", GateKind::And, &[c, e]);
    let tp = gate(&mut builder, "tp", GateKind::And, &[t, p]);
    let y = gate(&mut builder, "y", GateKind::Xor, &[tp, a]);
    let z = gate(&mut builder, "z", GateKind::Nand, &[d, q]);
    builder.add_flip_flop("a", da, a, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("b", db, b, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("c", dc, c, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("d", dd, d, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("e", de, e, Clock::rising(clk), Reset::None);
    builder.add_primary_output(y);
    builder.add_primary_output(io);
    builder.add_primary_output(z);
    build(builder)
}

/// The capture inputs of `weave` other than the clock, its primary
/// outputs and its flip-flops by chain, in the order of the scan tests.
const INPUTS: [&str; 3] = ["p", "q", "io"];
const OUTPUTS: [&str; 3] = ["y", "io", "z"];

/// The loads and inputs of four tests for `weave`, two of each capture
/// mode, with the expected values left to the simulators.
///
/// Provenance: original construction. The capture inputs are `p q io`,
/// chain 0 is `a b c` and chain 1 is `d e`. Every load vector is chosen
/// by hand and none is a palindrome.
fn skeletons() -> Vec<ScanTest> {
    vec![
        ScanTest {
            name: "idle count".to_owned(),
            capture: Capture::Single,
            load: vec![vec![true, true, false], vec![false, true]],
            pushed_out: Vec::new(),
            inputs: vec![false, true, true],
            outputs: vec![],
            response: vec![],
        },
        ScanTest {
            name: "launch on capture 1".to_owned(),
            capture: Capture::LaunchOnCapture,
            load: vec![vec![true, false, false], vec![true, true]],
            pushed_out: Vec::new(),
            inputs: vec![true, false, false],
            outputs: vec![],
            response: vec![],
        },
        ScanTest {
            name: "count again".to_owned(),
            capture: Capture::Single,
            load: vec![vec![false, true, true], vec![true, false]],
            pushed_out: Vec::new(),
            inputs: vec![true, true, false],
            outputs: vec![],
            response: vec![],
        },
        ScanTest {
            name: "launch on capture 2".to_owned(),
            capture: Capture::LaunchOnCapture,
            load: vec![vec![false, false, true], vec![false, false]],
            pushed_out: Vec::new(),
            inputs: vec![false, false, true],
            outputs: vec![],
            response: vec![],
        },
    ]
}

/// The flip-flop of `design` behind each position of each chain of
/// `stitched`. The stitcher numbers its cells in chain order, so they are
/// matched by name.
fn chains(design: &Design, stitched: &Stitched) -> Vec<Vec<ScanCellId>> {
    stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| {
            chain
                .flip_flops()
                .iter()
                .map(|&scanned| {
                    let name = stitched.design().flip_flop(scanned).name();
                    design
                        .netlist()
                        .scan_cells()
                        .find(|&cell| design.flip_flop(cell).name() == name)
                        .expect("stitching keeps every flip-flop")
                })
                .collect()
        })
        .collect()
}

fn tri(bit: bool) -> Tri {
    if bit {
        Tri::One
    } else {
        Tri::Zero
    }
}

fn expect(value: Tri) -> Expect {
    match value {
        Tri::Zero => Zero,
        Tri::One => One,
        Tri::Unknown => DontCare,
    }
}

fn known(value: Tri) -> Option<bool> {
    match value {
        Tri::Zero => Some(false),
        Tri::One => Some(true),
        Tri::Unknown => None,
    }
}

/// The simulator pattern of a test that loads `state`, per chain and
/// position, and captures with `inputs`, per capture input: one value per
/// combinational input of the netlist before scan, with the clock at 0.
fn stimulus(
    netlist: &Netlist,
    clock: NetId,
    cells: &[Vec<ScanCellId>],
    state: &[Vec<bool>],
    inputs: &[bool],
) -> Pattern {
    let position = |net: NetId| {
        netlist
            .combinational_inputs()
            .iter()
            .position(|&input| input == net)
            .expect("a pattern holds a bit for every combinational input")
    };
    let mut values = vec![Tri::Unknown; netlist.combinational_inputs().len()];
    values[position(clock)] = Tri::Zero;
    let capture: Vec<NetId> = netlist
        .primary_inputs()
        .iter()
        .copied()
        .filter(|&net| net != clock)
        .collect();
    assert_eq!(capture.len(), inputs.len(), "a bit per capture input");
    for (net, &bit) in capture.iter().zip(inputs) {
        values[position(*net)] = tri(bit);
    }
    for (chain, cells_of_chain) in cells.iter().enumerate() {
        for (at, &cell) in cells_of_chain.iter().enumerate() {
            values[position(netlist.scan_cell(cell).q)] = tri(state[chain][at]);
        }
    }
    Pattern::new(values)
}

/// The positions of the tests of `capture` mode among `tests`.
fn of_capture(tests: &[ScanTest], capture: Capture) -> Vec<usize> {
    tests
        .iter()
        .enumerate()
        .filter(|(_, test)| test.capture == capture)
        .map(|(index, _)| index)
        .collect()
}

/// The simulator patterns of `tests` by capture mode: those of the tests
/// at the indices of `indices`, built from their own loads and inputs.
fn stimuli(
    netlist: &Netlist,
    clock: NetId,
    cells: &[Vec<ScanCellId>],
    tests: &[ScanTest],
    indices: &[usize],
) -> Vec<Pattern> {
    indices
        .iter()
        .map(|&index| {
            stimulus(
                netlist,
                clock,
                cells,
                &tests[index].load,
                &tests[index].inputs,
            )
        })
        .collect()
}

/// Fills the expected outputs and responses of `tests` with the good
/// values of the simulators: [`FaultSimulator`] for a single capture and
/// [`TransitionSimulator`] for a launch on capture.
fn complete(design: &Design, stitched: &Stitched, tests: &mut [ScanTest]) {
    let netlist = design.netlist();
    let clock = design.flip_flop(ScanCellId(0)).clock().net;
    let cells = chains(design, stitched);
    let outputs = netlist.primary_outputs().len();
    for capture in [Capture::Single, Capture::LaunchOnCapture] {
        let indices = of_capture(tests, capture);
        let patterns = stimuli(netlist, clock, &cells, tests, &indices);
        let (primary, captured): (Vec<Vec<Tri>>, Vec<Vec<Vec<Tri>>>) = if capture == Capture::Single
        {
            let mut simulator = FaultSimulator::new(netlist);
            let reports = simulator.simulate(&patterns).expect("the patterns fit");
            let report = &reports[0];
            (
                indices
                    .iter()
                    .enumerate()
                    .map(|(lane, _)| {
                        (0..outputs)
                            .map(|o| report.good_outputs[o].lane(lane))
                            .collect()
                    })
                    .collect(),
                indices
                    .iter()
                    .enumerate()
                    .map(|(lane, _)| {
                        cells
                            .iter()
                            .map(|chain| {
                                chain
                                    .iter()
                                    .map(|&cell| {
                                        report.good_outputs[outputs + cell.index()].lane(lane)
                                    })
                                    .collect()
                            })
                            .collect()
                    })
                    .collect(),
            )
        } else {
            let mut simulator = TransitionSimulator::new(netlist);
            let reports = simulator.simulate(&patterns).expect("the patterns fit");
            let report = &reports[0];
            (
                indices
                    .iter()
                    .enumerate()
                    .map(|(lane, _)| {
                        (0..outputs)
                            .map(|o| report.good_outputs[o].lane(lane))
                            .collect()
                    })
                    .collect(),
                indices
                    .iter()
                    .enumerate()
                    .map(|(lane, _)| {
                        cells
                            .iter()
                            .map(|chain| {
                                chain
                                    .iter()
                                    .map(|&cell| report.captured[cell.index()].lane(lane))
                                    .collect()
                            })
                            .collect()
                    })
                    .collect(),
            )
        };
        for (lane, &index) in indices.iter().enumerate() {
            tests[index].outputs = primary[lane].iter().copied().map(expect).collect();
            tests[index].response = captured[lane]
                .iter()
                .map(|chain| chain.iter().copied().map(expect).collect())
                .collect();
        }
    }
}

/// The four tests of `weave`, completed by the simulators, with one
/// expected output and one expected response bit masked by hand in each.
fn weave_tests(design: &Design, stitched: &Stitched) -> Vec<ScanTest> {
    let mut tests = skeletons();
    complete(design, stitched, &mut tests);
    for (index, test) in tests.iter_mut().enumerate() {
        test.outputs[index % OUTPUTS.len()] = DontCare;
        let (chain, position) = (index % 2, index % test.response[index % 2].len());
        test.response[chain][position] = DontCare;
        assert!(
            test.outputs.iter().any(|bit| *bit != DontCare)
                && test.response.iter().flatten().any(|bit| *bit != DontCare),
            "{} still compares something",
            test.name
        );
    }
    tests
}

/// Returns `true` if `bits` reads the same backwards.
fn palindrome<T: PartialEq>(bits: &[T]) -> bool {
    bits.iter().eq(bits.iter().rev())
}

/// Two launch-on-shift tests of `weave`, built by [`launch_on_shift`] from
/// two tests of the [`LaunchOnShiftSimulator`], with one expected output
/// and one expected response bit masked by hand in each.
///
/// Provenance: original construction. Chain 0 is `a b c` and chain 1 is
/// `d e`. The loaded states and the capture inputs are chosen by hand, and
/// the pushed-out bits are `1 0` and `0 1`, so that a chain takes 1 and a
/// chain takes 0 in each. The expected values are the good values the
/// simulator reports.
fn shift_tests(design: &Design, stitched: &Stitched) -> Vec<ScanTest> {
    let netlist = design.netlist();
    let clock = design.flip_flop(ScanCellId(0)).clock().net;
    let cells = chains(design, stitched);
    let chosen = [
        (
            vec![vec![true, false, true], vec![true, false]],
            vec![true, true, false],
        ),
        (
            vec![vec![false, true, false], vec![false, false]],
            vec![false, false, true],
        ),
    ];
    let pushed = [[Tri::One, Tri::Zero], [Tri::Zero, Tri::One]];
    let tests: Vec<ShiftPattern> = chosen
        .into_iter()
        .zip(pushed)
        .map(|((state, inputs), pushed)| {
            ShiftPattern::new(stimulus(netlist, clock, &cells, &state, &inputs))
                .with_pushed_out(pushed)
        })
        .collect();
    let mut simulator =
        LaunchOnShiftSimulator::new(design, stitched).expect("the two-frame model describes weave");
    let reports = simulator
        .simulate(&tests)
        .expect("the tests fit the netlist");
    let mut tests = launch_on_shift(design, stitched, &tests, &reports[0], false)
        .expect("the batch fits its report");
    for (index, test) in tests.iter_mut().enumerate() {
        assert_eq!(test.capture, Capture::LaunchOnShift);
        assert!(test.outputs.iter().all(|bit| *bit != DontCare));
        test.outputs[index % OUTPUTS.len()] = DontCare;
        let (chain, position) = (index % 2, index % test.response[index % 2].len());
        test.response[chain][position] = DontCare;
        assert!(
            test.outputs.iter().any(|bit| *bit != DontCare)
                && test.response.iter().flatten().any(|bit| *bit != DontCare),
            "{} still compares something",
            test.name
        );
    }
    tests
}

/// The tests of [`weave_tests`] with those of [`shift_tests`] after the
/// first and at the end: a single capture, a launch on shift, a launch on
/// capture, a single capture, a launch on capture and a launch on shift.
fn mixed_tests(design: &Design, stitched: &Stitched) -> Vec<ScanTest> {
    let shifted = shift_tests(design, stitched);
    let mut tests = weave_tests(design, stitched);
    tests.insert(1, shifted[0].clone());
    tests.push(shifted[1].clone());
    tests
}

/// The edges of the clock of the document, split into the shifts and the
/// captures, with the scan enable at every edge.
struct Timing {
    shifts: Vec<Vec<Edge>>,
    captures: Vec<Vec<Edge>>,
}

/// Runs `text` and splits its clock edges into shifts, where `scan_en`
/// is 1, and captures, where it is 0, without asking that the two
/// alternate.
fn decode(text: &str) -> (Document, Vec<Vector>, Vec<Window>, Timing) {
    let document = read(text);
    let vectors = run(&document);
    let windows = windows(&vectors);
    let edges = edges(&vectors, "clk");
    let enable: Vec<bool> = edges
        .iter()
        .map(|edge| driven_at(&vectors, SCAN_EN, edge.time).expect("scan_en is driven"))
        .collect();
    let timing = Timing {
        shifts: runs(&edges, &enable, true),
        captures: runs(&edges, &enable, false),
    };
    (document, vectors, windows, timing)
}

/// Runs `text` as [`decode`] does, and checks that a shift comes before
/// and after every capture.
fn timing(text: &str) -> (Document, Vec<Vector>, Vec<Window>, Timing) {
    let decoded = decode(text);
    assert_eq!(
        decoded.3.shifts.len(),
        decoded.3.captures.len() + 1,
        "a shift before and after every capture"
    );
    decoded
}

// --- Against the bench ------------------------------------------------------

/// Checks what the document does against what the bench does, pattern by
/// pattern, and returns the first difference. What the bench can see is
/// checked: when its scan enable falls, its load edges one by one with the
/// bits on `scan_in`, its capture edges and their scan enable, the capture
/// inputs at every edge, the primary outputs it compares, and the scan
/// responses it compares, cycle by cycle of the shift after each pattern.
fn against_bench(
    text: &str,
    verilog: &str,
    tests: &[ScanTest],
    stitched: &Stitched,
) -> Result<(), String> {
    let (_, vectors, windows, timing) = decode(text);
    let bench = replay(verilog);
    let chains = stitched.chain_map().num_chains();
    assert_eq!(
        bench.edges.last().map(|edge| edge.pattern),
        Some(tests.len() - 1),
        "the bench replays every pattern"
    );
    for (index, test) in tests.iter().enumerate() {
        let who = format!("pattern {index} ({})", test.name);
        let edges: Vec<&ReplayEdge> = bench
            .edges
            .iter()
            .filter(|edge| edge.pattern == index)
            .collect();
        let load: Vec<&ReplayEdge> = edges
            .iter()
            .copied()
            .take_while(|edge| edge.enable)
            .collect();
        let capture: Vec<&ReplayEdge> = edges
            .iter()
            .skip(load.len())
            .copied()
            .take_while(|edge| !edge.unloading)
            .collect();
        let shift = &timing.shifts[index];
        let run = &timing.captures[index];
        let (start, bench_start) = (shift[0].time, load[0].time);

        let fall = first_drive_after(&vectors, SCAN_EN, "D", start).map(|at| at - start);
        let bench_fall = bench
            .enables
            .iter()
            .filter(|(at, value)| !value && *at > bench_start)
            .map(|(at, _)| at - bench_start)
            .min();
        if fall != bench_fall {
            return Err(format!(
                "{who}: scan_en falls {}ps after the load begins, the bench {}ps",
                fall.unwrap_or(-1),
                bench_fall.unwrap_or(-1)
            ));
        }
        if shift.len() != load.len() {
            return Err(format!(
                "{who}: {} load edges, the bench {}",
                shift.len(),
                load.len()
            ));
        }
        for (number, (edge, want)) in shift.iter().zip(&load).enumerate() {
            if edge.time - start != want.time - bench_start {
                return Err(format!(
                    "{who}: load edge {number} rises {}ps after the first, the bench {}ps",
                    edge.time - start,
                    want.time - bench_start
                ));
            }
            assert_eq!(want.scan_in.len(), chains, "a scan input per chain");
            for (chain, &bit) in want.scan_in.iter().enumerate() {
                let signal = format!("{SCAN_IN}[{chain}]");
                let driven = driven_at(&vectors, &signal, edge.time);
                if driven != Some(bit) {
                    return Err(format!(
                        "{who}: {signal} carries {driven:?} at load edge {number}, the bench {bit}"
                    ));
                }
            }
        }
        let (last, bench_last) = (shift.last().unwrap().time, load.last().unwrap().time);
        if run.len() != capture.len() {
            return Err(format!(
                "{who}: {} capture edges, the bench {}",
                run.len(),
                capture.len()
            ));
        }
        for (edge, want) in run.iter().zip(&capture) {
            if driven_at(&vectors, SCAN_EN, edge.time) != Some(want.enable) {
                return Err(format!(
                    "{who}: scan_en is {:?} at a capture edge, the bench {}",
                    driven_at(&vectors, SCAN_EN, edge.time),
                    want.enable
                ));
            }
        }
        for pair in 1..run.len() {
            if run[pair].time - run[pair - 1].time != capture[pair].time - capture[pair - 1].time {
                return Err(format!(
                    "{who}: a capture edge rises {}ps after the one before, the bench {}ps",
                    run[pair].time - run[pair - 1].time,
                    capture[pair].time - capture[pair - 1].time
                ));
            }
        }
        // The single capture and the launch on capture settle for a shift
        // period in the document, which the bench does not; a launch on
        // shift has no settle, and its capture follows its launch as in
        // the bench.
        if test.capture == Capture::LaunchOnShift
            && run[0].time - last != capture[0].time - bench_last
        {
            return Err(format!(
                "{who}: the capture rises {}ps after the launch, the bench {}ps",
                run[0].time - last,
                capture[0].time - bench_last
            ));
        }
        for (edge, want) in shift.iter().chain(run).zip(load.iter().chain(&capture)) {
            for (port, bit) in &want.ports {
                if driven_at(&vectors, port, edge.time) != Some(*bit) {
                    return Err(format!(
                        "{who}: {port} carries {:?} at {}ps, the bench {bit}",
                        driven_at(&vectors, port, edge.time),
                        edge.time
                    ));
                }
            }
        }
        let mut seen: Vec<(String, bool)> = windows
            .iter()
            .filter(|window| {
                OUTPUTS.contains(&window.signal.as_str())
                    && window.open > last
                    && window.close <= run.last().unwrap().time
            })
            .map(|window| (window.signal.clone(), window.value))
            .collect();
        let mut wanted: Vec<(String, bool)> = bench
            .compares
            .iter()
            .filter(|compare| compare.pattern == index && compare.unload.is_none())
            .map(|compare| (compare.signal.clone(), compare.expected))
            .collect();
        seen.sort();
        wanted.sort();
        if seen != wanted {
            return Err(format!(
                "{who}: the outputs compared are {seen:?}, the bench {wanted:?}"
            ));
        }
        let unload = &timing.shifts[index + 1];
        for (cycle, edge) in unload.iter().enumerate() {
            for chain in 0..chains {
                let signal = format!("{SCAN_OUT}[{chain}]");
                let seen: Vec<bool> = windows
                    .iter()
                    .filter(|window| window.signal == signal && window.vector == edge.vector)
                    .map(|window| window.value)
                    .collect();
                let wanted: Vec<bool> = bench
                    .compares
                    .iter()
                    .filter(|compare| {
                        compare.pattern == index
                            && compare.unload == Some(cycle)
                            && compare.signal == signal
                    })
                    .map(|compare| compare.expected)
                    .collect();
                if seen != wanted {
                    return Err(format!(
                        "{who}: {signal} compares {seen:?} at unload cycle {cycle}, the bench {wanted:?}"
                    ));
                }
            }
        }
    }
    let unload: Vec<usize> = timing.shifts[1..]
        .iter()
        .flatten()
        .map(|edge| edge.vector)
        .collect();
    if windows
        .iter()
        .any(|window| window.signal.starts_with(SCAN_OUT) && !unload.contains(&window.vector))
    {
        return Err("a scan response is compared outside an unload".to_owned());
    }
    Ok(())
}

/// Returns `text` with the launch of the pattern called `name` moved
/// before the load cycle that precedes it, so that its scan enable falls a
/// shift cycle early.
fn launch_a_cycle_early(text: &str, name: &str) -> String {
    let header = format!("Pattern \"{name}\" {{\n");
    let start = text.find(&header).expect("the pattern has a block") + header.len();
    let end = start + text[start..].find("\n}\n").expect("the block ends");
    let mut calls: Vec<&str> = text[start..end].split("  Call \"").collect();
    let launch = calls
        .iter()
        .position(|call| call.starts_with("shift_launch\""))
        .expect("the pattern launches on shift");
    calls.swap(launch - 1, launch);
    let mut early = String::with_capacity(text.len());
    early.push_str(&text[..start]);
    early.push_str(&calls.join("  Call \""));
    early.push_str(&text[end..]);
    early
}

// --- The tests --------------------------------------------------------------

#[test]
fn the_document_holds_the_blocks_of_the_subset_in_order() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let tests = weave_tests(&design, &stitched);
    let text = Stil::new(&stitched, tests.clone())
        .expect("the tests fit")
        .stil();
    let document = read(&text);

    assert!(text.starts_with("STIL 1.0;\n//"), "{text}");
    assert_eq!(document.version, "1.0");
    assert_eq!(
        document.block_order,
        [
            "stil",
            "header",
            "signals",
            "signalgroups",
            "scanstructures",
            "timing",
            "patternburst",
            "patternexec",
            "procedures",
            "pattern",
            "pattern",
            "pattern",
            "pattern",
        ]
    );
    assert_eq!(document.timing_domain, "dft_timing");
    assert_eq!(document.selected_timing, document.timing_domain);
    assert_eq!(document.selected_scan, document.scan_domain);
    assert_eq!(document.called_burst, document.burst);

    let kinds: Vec<(&str, &str)> = document
        .signals
        .iter()
        .map(|s| (s.name.as_str(), s.kind.as_str()))
        .collect();
    assert_eq!(
        kinds,
        [
            ("clk", "In"),
            ("p", "In"),
            ("q", "In"),
            ("io", "InOut"),
            ("y", "Out"),
            ("z", "Out"),
            ("scan_in[0]", "In"),
            ("scan_in[1]", "In"),
            ("scan_out[0]", "Out"),
            ("scan_out[1]", "Out"),
            ("scan_en", "In"),
        ]
    );
    let groups: HashMap<&str, &Vec<String>> = document
        .groups
        .iter()
        .map(|(name, members)| (name.as_str(), members))
        .collect();
    let names = |members: &[&str]| members.iter().map(|m| m.to_string()).collect::<Vec<_>>();
    assert_eq!(groups["dft_pi"], &names(&["p", "q"]));
    assert_eq!(groups["dft_io"], &names(&["io"]));
    assert_eq!(groups["dft_po"], &names(&["y", "z"]));
    assert_eq!(groups["dft_obs"], &names(&["y", "io", "z"]));
    assert_eq!(groups["dft_si"], &names(&["scan_in[0]", "scan_in[1]"]));
    assert_eq!(groups["dft_so"], &names(&["scan_out[0]", "scan_out[1]"]));
    assert_eq!(document.groups.len(), 6);

    assert_eq!(document.chains.len(), stitched.chain_map().num_chains());
    for (chain, described) in document.chains.iter().zip(stitched.chain_map().chains()) {
        assert_eq!(chain.length, described.length());
        assert_eq!(chain.scan_in, format!("{SCAN_IN}[{}]", described.index()));
        assert_eq!(chain.scan_out, format!("{SCAN_OUT}[{}]", described.index()));
        assert_eq!(chain.clock, "clk");
    }
    let tables: Vec<&str> = document.tables.iter().map(|t| t.name.as_str()).collect();
    assert_eq!(tables, ["dft_shift", "dft_at_speed"]);
    assert_eq!(document.tables[0].period, 10 * PS_PER_NS);
    assert_eq!(document.tables[1].period, 4 * PS_PER_NS);
    for table in &document.tables {
        let clock = document.waveforms(&table.name, "clk");
        assert_eq!(
            clock.iter().map(|w| w.selector).collect::<Vec<_>>(),
            ['0', 'P']
        );
    }
    assert_eq!(
        document
            .waveforms("dft_shift", "clk")
            .iter()
            .find(|w| w.selector == 'P')
            .unwrap()
            .events,
        vec![
            (0, "D".to_owned()),
            (5 * PS_PER_NS, "U".to_owned()),
            (7 * PS_PER_NS, "D".to_owned())
        ]
    );
    assert_eq!(
        document
            .waveforms("dft_at_speed", "clk")
            .iter()
            .find(|w| w.selector == 'P')
            .unwrap()
            .events,
        vec![(0, "U".to_owned()), (PS_PER_NS, "D".to_owned())]
    );
    let procedures: Vec<&str> = document
        .procedures
        .iter()
        .map(|p| p.name.as_str())
        .collect();
    assert_eq!(procedures, ["load_unload", "capture", "launch_capture"]);
    assert_eq!(
        document.burst_patterns,
        tests.iter().map(|t| t.name.clone()).collect::<Vec<_>>()
    );
    assert_eq!(
        document
            .patterns
            .iter()
            .map(|(name, _)| name.clone())
            .collect::<Vec<_>>(),
        document.burst_patterns
    );
}

#[test]
fn the_reader_recovers_every_pattern_from_the_document() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let tests = mixed_tests(&design, &stitched);
    assert_eq!(tests.len(), 6);
    assert_eq!(
        tests
            .iter()
            .filter(|t| t.capture == Capture::LaunchOnShift)
            .count(),
        2
    );
    for chain in 0..2 {
        assert!(
            tests.iter().any(|t| !palindrome(&t.load[chain])),
            "a load that is not a palindrome on chain {chain}"
        );
        assert!(
            tests.iter().any(|t| !palindrome(&t.response[chain])),
            "a response that is not a palindrome on chain {chain}"
        );
    }
    let text = Stil::new(&stitched, tests.clone())
        .expect("the tests fit")
        .stil();
    let (document, vectors, windows, timing) = timing(&text);
    let map = stitched.chain_map();
    let (shifts, chains) = (map.shift_cycles(), map.num_chains());
    let lengths: Vec<usize> = map.chains().iter().map(|chain| chain.length()).collect();
    assert_eq!(lengths, [3, 2]);

    // P + 1 shifts of M cycles, one cycle more where the pattern loads a
    // launch on shift, and a capture of the right number of edges after
    // each load but the last.
    assert_eq!(timing.shifts.len(), tests.len() + 1);
    assert_eq!(timing.captures.len(), tests.len());
    for (index, run) in timing.shifts.iter().enumerate() {
        let on_shift = tests
            .get(index)
            .is_some_and(|t| t.capture == Capture::LaunchOnShift);
        assert_eq!(run.len(), shifts + usize::from(on_shift), "shift {index}");
    }
    for (run, test) in timing.captures.iter().zip(&tests) {
        assert_eq!(
            run.len(),
            match test.capture {
                Capture::Single | Capture::LaunchOnShift => 1,
                Capture::LaunchOnCapture => 2,
            },
            "the capture of {}",
            test.name
        );
    }
    for (shift, capture) in timing.shifts.iter().zip(&timing.captures) {
        assert!(shift.last().unwrap().time < capture[0].time);
    }
    for (capture, shift) in timing.captures.iter().zip(timing.shifts.iter().skip(1)) {
        assert!(capture.last().unwrap().time < shift[0].time);
    }

    // The loads: a shift register per chain takes what scan_in carried at
    // every edge of the shift, and holds the loaded state at the end.
    for (index, test) in tests.iter().enumerate() {
        for (chain, &length) in lengths.iter().enumerate() {
            let mut register: Vec<bool> = Vec::new();
            for cycle in &timing.shifts[index] {
                let bit = driven_at(&vectors, &format!("{SCAN_IN}[{chain}]"), cycle.time)
                    .expect("scan_in is driven");
                register.insert(0, bit);
                register.truncate(length);
            }
            assert_eq!(register, test.load[chain], "the load of {}", test.name);
        }
    }
    // The final shift drives 0 on every scan_in, and every drive is binary.
    for cycle in &timing.shifts[tests.len()] {
        for chain in 0..chains {
            assert_eq!(
                driven_at(&vectors, &format!("{SCAN_IN}[{chain}]"), cycle.time),
                Some(false),
                "the final shift drives 0"
            );
        }
    }
    for vector in &vectors {
        for (signal, _, event) in &vector.events {
            if signal.starts_with(SCAN_IN) || signal == "p" || signal == "q" {
                assert!(event == "D" || event == "U", "{signal} {event}");
            }
            if signal == "io" {
                assert!(
                    matches!(event.as_str(), "D" | "U" | "l" | "h" | "X"),
                    "{signal} {event}"
                );
            }
        }
    }

    // The responses: the window before edge t of shift s compares the
    // position L - 1 - t of the response of pattern s - 1, and nothing
    // else is compared on scan_out, before the first capture or past the
    // end of a short chain.
    for (shift, run) in timing.shifts.iter().enumerate() {
        for (chain, &length) in lengths.iter().enumerate() {
            let signal = format!("{SCAN_OUT}[{chain}]");
            for (cycle, edge) in run.iter().enumerate() {
                let found: Vec<&Window> = windows
                    .iter()
                    .filter(|w| w.signal == signal && w.vector == edge.vector)
                    .collect();
                let wanted = match (shift.checked_sub(1), length.checked_sub(cycle + 1)) {
                    (Some(test), Some(position)) => tests[test].response[chain][position].known(),
                    _ => None,
                };
                assert_eq!(
                    found.len(),
                    usize::from(wanted.is_some()),
                    "chain {chain}, cycle {cycle} of shift {shift}"
                );
                if let Some(value) = wanted {
                    assert_eq!(
                        found[0].value, value,
                        "chain {chain}, cycle {cycle} of shift {shift}"
                    );
                }
                for window in &found {
                    // Sampled after the period opens and before its edge.
                    assert!(
                        window.open >= edge.time - 5 * PS_PER_NS && window.close <= edge.time,
                        "{window:?}"
                    );
                }
            }
        }
    }
    for window in &windows {
        if window.signal.starts_with(SCAN_OUT) {
            assert!(
                timing
                    .shifts
                    .iter()
                    .flatten()
                    .any(|edge| edge.vector == window.vector),
                "scan_out is compared in a shift: {window:?}"
            );
        }
    }

    // The captures: the inputs at every functional edge, the outputs
    // sampled between the load and the capture edge, and nowhere else.
    let at_speed = document
        .tables
        .iter()
        .find(|table| table.name == "dft_at_speed")
        .expect("the at-speed table");
    for (index, (run, test)) in timing.captures.iter().zip(&tests).enumerate() {
        let (launch, capture) = (run[0], run[run.len() - 1]);
        let last_shift = timing.shifts[index].last().unwrap().time;
        for (signal, &bit) in INPUTS.iter().zip(&test.inputs) {
            for edge in run {
                assert_eq!(
                    driven_at(&vectors, signal, edge.time),
                    Some(bit),
                    "{signal} at the capture of {}",
                    test.name
                );
            }
        }
        let compared: Vec<&Window> = windows
            .iter()
            .filter(|w| {
                OUTPUTS.contains(&w.signal.as_str())
                    && w.open > last_shift
                    && w.close <= capture.time
            })
            .collect();
        let mut seen: Vec<(String, bool)> = compared
            .iter()
            .map(|w| (w.signal.clone(), w.value))
            .collect();
        let mut wanted: Vec<(String, bool)> = test
            .outputs
            .iter()
            .enumerate()
            .filter_map(|(o, bit)| bit.known().map(|value| (OUTPUTS[o].to_owned(), value)))
            .collect();
        seen.sort();
        wanted.sort();
        assert_eq!(seen, wanted, "the outputs of {}", test.name);
        for (o, bit) in test.outputs.iter().enumerate() {
            assert_eq!(
                compared.iter().any(|w| w.signal == OUTPUTS[o]),
                bit.known().is_some(),
                "a don't care opens no window: {} output {o}",
                test.name
            );
        }
        for window in &compared {
            assert!(
                window.open > last_shift && window.close <= capture.time,
                "{window:?}"
            );
        }
        match test.capture {
            Capture::Single => {
                assert_eq!(run.len(), 1);
                // Compared after scan_en fell and before the capture edge.
                let fell = vectors[run[0].vector].start;
                assert!(compared
                    .iter()
                    .all(|w| w.open >= fell && w.close <= capture.time));
                assert_eq!(
                    capture.time - fell,
                    5 * PS_PER_NS,
                    "the clock rises 5ns into the capture period"
                );
            }
            Capture::LaunchOnCapture => {
                assert_eq!(capture.time - launch.time, at_speed.period);
                assert!(
                    capture.time - launch.time < document.tables[0].period,
                    "at speed"
                );
                assert!(
                    compared
                        .iter()
                        .all(|w| w.open > launch.time && w.close <= capture.time),
                    "sampled between the edges"
                );
                assert_eq!(vectors[launch.vector].table, "dft_at_speed");
                assert_eq!(vectors[capture.vector].table, "dft_at_speed");
                for signal in INPUTS {
                    assert_eq!(
                        driven_at(&vectors, signal, launch.time),
                        driven_at(&vectors, signal, capture.time)
                    );
                }
            }
            Capture::LaunchOnShift => {
                let launch = timing.shifts[index].last().unwrap();
                // The launch edge is the last load edge, and the capture
                // follows it at speed, as under launch on capture.
                assert_eq!(capture.time - launch.time, at_speed.period);
                assert!(
                    capture.time - launch.time < document.tables[0].period,
                    "at speed"
                );
                assert!(
                    compared
                        .iter()
                        .all(|w| w.open > launch.time && w.close <= capture.time),
                    "sampled after the launch and before the capture"
                );
                assert_eq!(vectors[launch.vector].table, "dft_shift_launch");
                assert_eq!(vectors[capture.vector].table, "dft_at_speed");
                for signal in INPUTS {
                    assert_eq!(
                        driven_at(&vectors, signal, launch.time),
                        driven_at(&vectors, signal, capture.time)
                    );
                }
            }
        }
    }
    for window in &windows {
        if OUTPUTS.contains(&window.signal.as_str()) {
            assert!(
                timing
                    .shifts
                    .iter()
                    .zip(&timing.captures)
                    .any(|(shift, run)| window.open > shift.last().unwrap().time
                        && window.close <= run.last().unwrap().time),
                "a primary output is compared outside a capture: {window:?}"
            );
        }
    }
    // Nothing else is compared.
    for window in &windows {
        assert!(
            window.signal.starts_with(SCAN_OUT) || OUTPUTS.contains(&window.signal.as_str()),
            "{window:?}"
        );
    }
    // The scan enable settles for a whole shift period before a launch.
    for (run, test) in timing.captures.iter().zip(&tests) {
        if test.capture == Capture::LaunchOnCapture {
            let settle = &vectors[run[0].vector - 1];
            assert_eq!(settle.table, "dft_shift");
            assert_eq!(driven_at(&vectors, SCAN_EN, settle.start), Some(false));
            assert!(!settle
                .events
                .iter()
                .any(|(signal, _, event)| signal == "clk" && event == "U"));
        }
    }
}

#[test]
fn a_final_single_capture_masks_the_inout_during_unload() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let test = weave_tests(&design, &stitched).remove(0);
    assert_eq!(test.capture, Capture::Single);
    assert_eq!(test.outputs[1], One);
    let text = Stil::new(&stitched, vec![test]).unwrap().stil();
    let (_, vectors, windows, timing) = timing(&text);

    let capture = timing.captures[0][0];
    let unload = &timing.shifts[1];
    let io_windows: Vec<_> = windows
        .iter()
        .filter(|window| window.signal == "io")
        .collect();
    assert_eq!(io_windows.len(), 1);
    assert_eq!(io_windows[0].vector, capture.vector);
    assert!(io_windows[0].value && io_windows[0].close < capture.time);
    let restore = &vectors[capture.vector + 1];
    assert!(restore
        .events
        .iter()
        .any(|(signal, _, event)| signal == "io" && event == "X"));
    assert!(capture.vector + 1 < unload[0].vector);
    assert_eq!(driven_at(&vectors, "io", capture.time), Some(true));
    for edge in unload {
        assert_eq!(driven_at(&vectors, "io", edge.time), Some(true));
    }
}

#[test]
fn the_decoded_stimuli_detect_the_faults_of_the_originals() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let tests = weave_tests(&design, &stitched);
    let netlist = design.netlist();
    let clock = design.flip_flop(ScanCellId(0)).clock().net;
    let cells = chains(&design, &stitched);
    let lengths: Vec<usize> = stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| chain.length())
        .collect();
    let outputs = netlist.primary_outputs().len();
    let text = Stil::new(&stitched, tests.clone())
        .expect("the tests fit")
        .stil();
    let (document, vectors, windows, timing) = timing(&text);
    let _ = document;

    // The stimuli as the reader decodes them: the state each load leaves
    // in the chains, and the inputs at the launch edge.
    let decoded: Vec<Pattern> = (0..tests.len())
        .map(|index| {
            let mut state = vec![Vec::new(); lengths.len()];
            for cycle in &timing.shifts[index] {
                for (chain, &length) in lengths.iter().enumerate() {
                    let bit = driven_at(&vectors, &format!("{SCAN_IN}[{chain}]"), cycle.time)
                        .expect("scan_in is driven");
                    state[chain].insert(0, bit);
                    state[chain].truncate(length);
                }
            }
            let inputs: Vec<bool> = INPUTS
                .iter()
                .map(|signal| {
                    driven_at(&vectors, signal, timing.captures[index][0].time).expect("an input")
                })
                .collect();
            stimulus(netlist, clock, &cells, &state, &inputs)
        })
        .collect();
    let pick = |indices: &[usize], patterns: &[Pattern]| -> Vec<Pattern> {
        indices
            .iter()
            .map(|&index| patterns[index].clone())
            .collect()
    };

    // The decoded stimuli are the originals, pattern for pattern.
    for (index, test) in tests.iter().enumerate() {
        assert_eq!(
            decoded[index],
            stimulus(netlist, clock, &cells, &test.load, &test.inputs),
            "the stimulus of {}",
            test.name
        );
    }

    // The stuck-at detections of the single captures.
    let single = of_capture(&tests, Capture::Single);
    let stuck = |patterns: &[Pattern]| -> Vec<(StuckAtFault, usize)> {
        let mut simulator = FaultSimulator::new(netlist);
        simulator.simulate(patterns).expect("the patterns fit");
        simulator
            .detections()
            .iter()
            .map(|d| (d.fault, d.pattern))
            .collect()
    };
    let original = stuck(&stimuli(netlist, clock, &cells, &tests, &single));
    let replayed = stuck(&pick(&single, &decoded));
    assert!(!original.is_empty(), "the single captures detect faults");
    assert_eq!(original, replayed);

    // The transition detections of the launches on capture.
    let launched = of_capture(&tests, Capture::LaunchOnCapture);
    let transition = |patterns: &[Pattern]| -> Vec<(TransitionFault, usize)> {
        let mut simulator = TransitionSimulator::new(netlist);
        simulator.simulate(patterns).expect("the patterns fit");
        simulator
            .detections()
            .iter()
            .map(|d| (d.fault, d.pattern))
            .collect()
    };
    let original_launches = transition(&stimuli(netlist, clock, &cells, &tests, &launched));
    let replayed_launches = transition(&pick(&launched, &decoded));
    assert!(!original_launches.is_empty(), "the launches detect faults");
    assert_eq!(original_launches, replayed_launches);

    // The expected values the reader decodes are the good circuit's,
    // wherever a window opens; the masks are where the tests put them.
    let mut simulator = FaultSimulator::new(netlist);
    let reports = simulator
        .simulate(&stimuli(netlist, clock, &cells, &tests, &single))
        .expect("the patterns fit");
    let mut simulator = TransitionSimulator::new(netlist);
    let launches = simulator
        .simulate(&stimuli(netlist, clock, &cells, &tests, &launched))
        .expect("the patterns fit");
    for (index, test) in tests.iter().enumerate() {
        let (lane, good_outputs, good_state): (
            usize,
            &Vec<dft_atpg::sim::Logic>,
            &Vec<dft_atpg::sim::Logic>,
        ) = match test.capture {
            Capture::Single => {
                let report = &reports[0];
                (
                    single.iter().position(|&i| i == index).unwrap(),
                    &report.good_outputs,
                    &report.good_outputs,
                )
            }
            Capture::LaunchOnCapture => {
                let report = &launches[0];
                (
                    launched.iter().position(|&i| i == index).unwrap(),
                    &report.good_outputs,
                    &report.captured,
                )
            }
            // `weave_tests` captures once or launches on capture.
            Capture::LaunchOnShift => unreachable!("a launch on shift among the tests"),
        };
        let last_shift = timing.shifts[index].last().unwrap().time;
        let capture = timing.captures[index].last().unwrap().time;
        for (o, signal) in OUTPUTS.iter().enumerate() {
            let window = windows
                .iter()
                .find(|w| w.signal == *signal && w.open > last_shift && w.close <= capture);
            match (test.outputs[o].known(), window) {
                (Some(value), Some(window)) => {
                    assert_eq!(window.value, value);
                    assert_eq!(
                        known(good_outputs[o].lane(lane)),
                        Some(window.value),
                        "{} output {signal}",
                        test.name
                    );
                }
                (None, None) => {}
                _ => panic!("{} output {signal}: {window:?}", test.name),
            }
        }
        for (chain, cells_of_chain) in cells.iter().enumerate() {
            for (position, &cell) in cells_of_chain.iter().enumerate() {
                let cycle = lengths[chain] - 1 - position;
                let edge = timing.shifts[index + 1][cycle];
                let window = windows.iter().find(|w| {
                    w.signal == format!("{SCAN_OUT}[{chain}]") && w.vector == edge.vector
                });
                let good = match test.capture {
                    Capture::Single => good_state[outputs + cell.index()].lane(lane),
                    Capture::LaunchOnCapture => good_state[cell.index()].lane(lane),
                    Capture::LaunchOnShift => unreachable!("a launch on shift among the tests"),
                };
                match (test.response[chain][position].known(), window) {
                    (Some(value), Some(window)) => {
                        assert_eq!(window.value, value);
                        assert_eq!(
                            known(good),
                            Some(window.value),
                            "{} chain {chain} position {position}",
                            test.name
                        );
                    }
                    (None, None) => {}
                    _ => panic!(
                        "{} chain {chain} position {position}: {window:?}",
                        test.name
                    ),
                }
            }
        }
    }
}

/// A design with the names a STIL writer has to quote.
///
/// Provenance: original construction. One flip-flop `f` with
/// `f' = f XOR in XOR x$1`, where `in` spells a keyword of STIL and `x$1`
/// is no identifier of it, and an input with the prefix the document would
/// otherwise give its own names, which is also a primary output.
fn quirky() -> Design {
    let mut builder = DesignBuilder::new("quirky");
    let clk = input(&mut builder, "clk");
    let in_ = input(&mut builder, "in");
    let odd = input(&mut builder, "x$1");
    let dft_pi = input(&mut builder, "dft_pi");
    let (f, x) = (builder.net("f"), builder.net("x"));
    builder.add_gate(GateKind::Xor, x, &[f, in_, odd]);
    builder.add_flip_flop("f", x, f, Clock::rising(clk), Reset::None);
    builder.add_primary_output(f);
    builder.add_primary_output(dft_pi);
    build(builder)
}

#[test]
fn a_name_that_needs_quotes_is_written_quoted() {
    let design = quirky();
    let stitched = stitch(&design, 1);
    let test = ScanTest {
        name: "a name with spaces".to_owned(),
        capture: Capture::Single,
        load: vec![vec![false]],
        pushed_out: Vec::new(),
        inputs: vec![true, false, false],
        outputs: vec![One, Zero],
        response: vec![vec![One]],
    };
    let text = Stil::new(&stitched, vec![test])
        .expect("the test fits")
        .stil();
    assert!(text.contains("  \"in\" In;\n"), "{text}");
    assert!(text.contains("  \"x$1\" In;\n"), "{text}");
    assert!(text.contains("  \"clk\" In;\n"), "{text}");
    assert!(
        text.contains("Pattern \"a name with spaces\" {\n"),
        "{text}"
    );
    assert!(
        text.contains("PatList {\n    \"a name with spaces\";\n  }\n"),
        "{text}"
    );
    assert!(text.contains("  dft1_pi = '\"in\" + \"x$1\"';\n"), "{text}");
    assert!(text.contains("  dft1_io = '\"dft_pi\"';\n"), "{text}");
    let document = read(&text);
    let names: Vec<&str> = document.signals.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(
        names,
        [
            "clk",
            "in",
            "x$1",
            "dft_pi",
            "f",
            "scan_in[0]",
            "scan_out[0]",
            "scan_en"
        ]
    );
    assert_eq!(
        document.groups[0],
        (
            "dft1_pi".to_owned(),
            vec!["in".to_owned(), "x$1".to_owned()]
        )
    );
    assert!(document
        .groups
        .iter()
        .any(|(name, members)| name == "dft1_obs" && members == &["f", "dft_pi"]));
    assert_eq!(document.timing_domain, "dft1_timing");
    timing(&text);
}

#[test]
fn a_name_that_cannot_be_written_is_refused() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let good = weave_tests(&design, &stitched).remove(0);
    for bad in ["quote\"inside", "back\\slash", "line\nbreak", "tab\there"] {
        let mut test = good.clone();
        test.name = bad.to_owned();
        let error = Stil::new(&stitched, vec![test]).expect_err("the name is refused");
        assert_eq!(
            error,
            StilError::Name {
                what: "pattern",
                name: bad.to_owned()
            }
        );
        assert!(
            error.to_string().contains("cannot be written in STIL"),
            "{error}"
        );
        assert!(std::error::Error::source(&error).is_none());
    }
}

#[test]
fn duplicate_pattern_names_are_refused() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let test = weave_tests(&design, &stitched).remove(0);
    let name = test.name.clone();
    assert_eq!(
        Stil::new(&stitched, vec![test.clone(), test]).unwrap_err(),
        StilError::DuplicatePatternName { name }
    );
}

/// A launch on shift is written as the bench replays it: the load of
/// `M + 1` edges, with the pushed-out bit at edge `M - L` and the bit of
/// position `p` at edge `M - p`; the launch edge 10ns after the shift edge
/// before it with `scan_en` at 1, the pulse and `scan_en` ending 2ns
/// later; the outputs compared around the sample of the bench and before
/// the capture; and the capture 4ns after the launch as the one
/// functional edge. The document captures once and launches on capture
/// too, and every pattern is held to the bench.
#[test]
fn a_launch_on_shift_is_written_as_the_bench_replays_it() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let tests = mixed_tests(&design, &stitched);
    let text = Stil::new(&stitched, tests.clone())
        .expect("the tests fit")
        .stil();
    let verilog = Testbench::new(&stitched, tests.clone())
        .expect("the tests fit")
        .verilog();
    let (document, vectors, windows, timing) = timing(&text);
    let map = stitched.chain_map();
    let (shifts, chains) = (map.shift_cycles(), map.num_chains());
    let lengths: Vec<usize> = map.chains().iter().map(|chain| chain.length()).collect();
    assert_eq!((shifts, chains), (3, 2));
    assert_eq!(lengths, [3, 2], "chains of unequal length");

    // The table and the procedure of the launch edge.
    let tables: Vec<&str> = document.tables.iter().map(|t| t.name.as_str()).collect();
    assert_eq!(tables, ["dft_shift", "dft_shift_launch", "dft_at_speed"]);
    let procedures: Vec<&str> = document
        .procedures
        .iter()
        .map(|p| p.name.as_str())
        .collect();
    assert_eq!(
        procedures,
        ["load_unload", "capture", "launch_capture", "shift_launch"]
    );
    let table = &document.tables[1];
    assert_eq!(table.period, 9 * PS_PER_NS);
    let events = |signal: &str, selector: char| {
        document
            .waveforms(&table.name, signal)
            .iter()
            .find(|waveform| waveform.selector == selector)
            .expect("a waveform")
            .events
            .clone()
    };
    assert_eq!(
        events("clk", 'P'),
        [
            (0, "D".to_owned()),
            (5 * PS_PER_NS, "U".to_owned()),
            (7 * PS_PER_NS, "D".to_owned())
        ]
    );
    assert_eq!(
        events(SCAN_EN, '1'),
        [(0, "U".to_owned()), (7 * PS_PER_NS, "D".to_owned())]
    );
    assert_eq!(
        events("y", 'H'),
        [(7 * PS_PER_NS, "h".to_owned()), (8_500, "X".to_owned())]
    );
    assert_eq!(
        events("io", 'L'),
        [(7 * PS_PER_NS, "l".to_owned()), (8_500, "X".to_owned())]
    );
    assert_eq!(events("io", '1'), [(0, "U".to_owned())]);
    assert_eq!(events("scan_in[0]", '1'), [(0, "U".to_owned())]);

    // Every pattern replays as the bench replays it, the launches on
    // shift among the others: their loads, their inputs at every edge,
    // their compared outputs, and the response of each in the shift after.
    against_bench(&text, &verilog, &tests, &stitched).expect("the document is the bench's");

    let bench = replay(&verilog);
    let shifted: Vec<usize> = tests
        .iter()
        .enumerate()
        .filter(|(_, test)| test.capture == Capture::LaunchOnShift)
        .map(|(index, _)| index)
        .collect();
    assert_eq!(shifted, [1, 5]);
    for index in shifted {
        let test = &tests[index];
        let who = &test.name;
        assert_eq!(
            test.pushed_out.iter().filter(|bit| **bit).count(),
            1,
            "{who}: a chain pushes out 1 and a chain 0"
        );
        assert!(test.outputs.contains(&DontCare));
        let run = &timing.shifts[index];
        assert_eq!(run.len(), shifts + 1, "{who}: M + 1 load edges");
        for (chain, &length) in lengths.iter().enumerate() {
            let signal = format!("{SCAN_IN}[{chain}]");
            for edge in &run[..shifts - length] {
                assert_eq!(
                    driven_at(&vectors, &signal, edge.time),
                    Some(false),
                    "{who}: {signal} is padding before edge M - L"
                );
            }
            assert_eq!(
                driven_at(&vectors, &signal, run[shifts - length].time),
                Some(test.pushed_out[chain]),
                "{who}: {signal} takes its pushed-out bit at edge M - L"
            );
            for position in 0..length {
                assert_eq!(
                    driven_at(&vectors, &signal, run[shifts - position].time),
                    Some(test.load[chain][position]),
                    "{who}: {signal} takes position {position} at edge M - p"
                );
            }
        }
        let launch = run.last().unwrap();
        assert_eq!(
            launch.time - run[run.len() - 2].time,
            10 * PS_PER_NS,
            "{who}: the launch rises 10ns after the shift edge before it"
        );
        assert_eq!(vectors[launch.vector].table, "dft_shift_launch");
        assert_eq!(
            driven_at(&vectors, SCAN_EN, launch.time),
            Some(true),
            "{who}: scan_en is 1 at the launch"
        );
        assert_eq!(
            first_drive_after(&vectors, "clk", "D", launch.time),
            Some(launch.time + 2 * PS_PER_NS),
            "{who}: the launch pulse ends 2ns after the launch"
        );
        assert_eq!(
            first_drive_after(&vectors, SCAN_EN, "D", launch.time),
            Some(launch.time + 2 * PS_PER_NS),
            "{who}: scan_en falls 2ns after the launch"
        );
        assert!(
            !windows
                .iter()
                .any(|window| window.signal.starts_with(SCAN_OUT)
                    && window.vector == launch.vector),
            "{who}: nothing is compared on scan_out at the launch"
        );

        // The bench samples the outputs 3ns after its launch edge and
        // captures 4ns after it.
        let bench_launch = bench
            .edges
            .iter()
            .rfind(|edge| edge.pattern == index && edge.enable && !edge.unloading)
            .unwrap()
            .time;
        let samples: Vec<&ReplayCompare> = bench
            .compares
            .iter()
            .filter(|compare| compare.pattern == index && compare.unload.is_none())
            .collect();
        assert!(
            !samples.is_empty()
                && samples
                    .iter()
                    .all(|sample| sample.time - bench_launch == 3 * PS_PER_NS),
            "{who}: the bench samples at launch + 3: {samples:?}"
        );
        let bench_capture = bench
            .edges
            .iter()
            .find(|edge| edge.pattern == index && !edge.enable)
            .unwrap();
        assert_eq!(bench_capture.time - bench_launch, 4 * PS_PER_NS);

        // The next rising edge is the one functional capture, 4ns after
        // the launch, with scan_en at 0.
        assert_eq!(
            timing.captures[index].len(),
            1,
            "{who}: one functional edge"
        );
        let capture = timing.captures[index][0];
        assert_eq!(capture.time - launch.time, 4 * PS_PER_NS, "{who}: at speed");
        assert_eq!(vectors[capture.vector].table, "dft_at_speed");
        assert_eq!(
            driven_at(&vectors, SCAN_EN, capture.time),
            Some(false),
            "{who}: scan_en is 0 at the capture"
        );
        let all = edges(&vectors, "clk");
        let at = all
            .iter()
            .position(|edge| edge.time == launch.time)
            .unwrap();
        assert_eq!(
            all[at + 1].time,
            capture.time,
            "{who}: no edge between the launch and the capture"
        );

        // The compare window holds the sample of the bench and ends
        // before or at the capture.
        let compared: Vec<&Window> = windows
            .iter()
            .filter(|window| {
                OUTPUTS.contains(&window.signal.as_str()) && window.vector == launch.vector
            })
            .collect();
        assert_eq!(compared.len(), samples.len(), "{who}: a window per sample");
        for sample in samples {
            let at = launch.time + (sample.time - bench_launch);
            let window = compared
                .iter()
                .find(|window| window.signal == sample.signal);
            assert_eq!(
                window
                    .filter(|w| (w.open..w.close).contains(&at))
                    .map(|w| w.value),
                Some(sample.expected),
                "{who}: {} at the bench sample {at}ps, window {window:?}",
                sample.signal
            );
        }
        assert!(compared.iter().all(|w| w.close <= capture.time));
        for signal in INPUTS {
            assert_eq!(
                driven_at(&vectors, signal, launch.time),
                driven_at(&vectors, signal, capture.time),
                "{who}: {signal} is held over both frames"
            );
        }
    }
}

/// The comparison with the bench finds a launch whose scan enable falls
/// one shift cycle early.
#[test]
fn a_launch_whose_scan_enable_falls_a_shift_cycle_early_differs_from_the_bench() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let tests = mixed_tests(&design, &stitched);
    let text = Stil::new(&stitched, tests.clone())
        .expect("the tests fit")
        .stil();
    let verilog = Testbench::new(&stitched, tests.clone())
        .expect("the tests fit")
        .verilog();
    against_bench(&text, &verilog, &tests, &stitched).expect("the document is the bench's");

    let index = tests
        .iter()
        .position(|test| test.capture == Capture::LaunchOnShift)
        .unwrap();
    let early = launch_a_cycle_early(&text, &tests[index].name);
    assert_ne!(early, text);
    let (_, good, _, good_timing) = timing(&text);
    let (_, vectors, _, timing) = decode(&early);
    let (start, early_start) = (
        good_timing.shifts[index][0].time,
        timing.shifts[index][0].time,
    );
    assert_eq!(start, early_start);
    let fell = first_drive_after(&good, SCAN_EN, "D", start).unwrap() - start;
    let falls = first_drive_after(&vectors, SCAN_EN, "D", start).unwrap() - start;
    assert_eq!(
        fell - falls,
        10 * PS_PER_NS,
        "the scan enable falls one shift cycle early"
    );
    let difference = against_bench(&early, &verilog, &tests, &stitched)
        .expect_err("the bench tells the difference");
    assert_eq!(
        difference,
        format!(
            "pattern {index} ({}): scan_en falls {falls}ps after the load begins, the bench {fell}ps",
            tests[index].name
        )
    );
}

/// The `pushed_out` of a launch on shift has one bit per chain, as the
/// bench requires, and belongs to a launch on shift alone.
#[test]
fn a_launch_on_shift_with_a_wrong_pushed_out_count_is_refused() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let good = shift_tests(&design, &stitched);
    for found in [0, 1, 3] {
        let mut test = good[0].clone();
        test.pushed_out = vec![false; found];
        let expected = PatternError::PushedOutCount {
            pattern: 0,
            name: good[0].name.clone(),
            expected: 2,
            found,
        };
        let error = Stil::new(&stitched, vec![test.clone()]).expect_err("refused");
        assert_eq!(error, StilError::Pattern(expected.clone()));
        assert_eq!(
            std::error::Error::source(&error).map(|e| e.to_string()),
            Some(expected.to_string())
        );
        assert_eq!(
            Testbench::new(&stitched, vec![test]).unwrap_err(),
            expected,
            "the bench refuses it the same way"
        );
    }
    // The second pattern is checked after the first.
    let mut second = good[1].clone();
    second.pushed_out.pop();
    assert_eq!(
        Stil::new(&stitched, vec![good[0].clone(), second]).unwrap_err(),
        StilError::Pattern(PatternError::PushedOutCount {
            pattern: 1,
            name: good[1].name.clone(),
            expected: 2,
            found: 1,
        })
    );
    let mut stray = weave_tests(&design, &stitched).remove(0);
    stray.pushed_out = vec![false, false];
    assert_eq!(
        Stil::new(&stitched, vec![stray]).unwrap_err(),
        StilError::Pattern(PatternError::PushedOutCount {
            pattern: 0,
            name: "idle count".to_owned(),
            expected: 0,
            found: 2,
        })
    );
    // A pattern the Verilog bench takes is one the document takes.
    let tests = mixed_tests(&design, &stitched);
    assert!(Testbench::new(&stitched, tests.clone()).is_ok());
    assert_eq!(
        Stil::new(&stitched, tests.clone()).unwrap().patterns(),
        &tests[..]
    );
}

/// The bytes of a batch with no launch on shift are those captured on the
/// build base, and the launch on shift adds its table and procedure alone.
#[test]
fn stuck_at_and_launch_on_capture_patterns_keep_their_bytes() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let tests = weave_tests(&design, &stitched);
    assert!(tests
        .iter()
        .all(|test| test.capture != Capture::LaunchOnShift));
    let text = Stil::new(&stitched, tests).expect("the tests fit").stil();
    assert_eq!(
        text,
        include_str!("fixtures/stuck_at_and_launch_on_capture.stil")
    );
    assert!(!text.contains("shift_launch"), "{text}");
}

#[test]
fn an_oversize_signal_name_is_refused() {
    let mut builder = DesignBuilder::new("wide_name");
    let clk = input(&mut builder, "clk");
    let name = "d".repeat(1023);
    let d = input(&mut builder, &name);
    let state = builder.net("state");
    builder.add_flip_flop("state", d, state, Clock::rising(clk), Reset::None);
    let design = build(builder);
    let stitched = stitch(&design, 1);
    assert_eq!(
        Stil::new(&stitched, vec![]).unwrap_err(),
        StilError::Name {
            what: "signal",
            name
        }
    );
}

#[test]
fn a_malformed_pattern_is_refused() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let good = weave_tests(&design, &stitched);
    let mut cases = Vec::new();
    let mut test = good[0].clone();
    test.load[0].pop();
    cases.push((
        test,
        PatternError::ChainLength {
            pattern: 0,
            name: "idle count".to_owned(),
            field: "load",
            chain: 0,
            expected: 3,
            found: 2,
        },
    ));
    let mut test = good[1].clone();
    test.response.pop();
    cases.push((
        test,
        PatternError::ChainCount {
            pattern: 0,
            name: "launch on capture 1".to_owned(),
            field: "response",
            expected: 2,
            found: 1,
        },
    ));
    let mut test = good[2].clone();
    test.inputs.push(false);
    cases.push((
        test,
        PatternError::InputCount {
            pattern: 0,
            name: "count again".to_owned(),
            expected: 3,
            found: 4,
        },
    ));
    let mut test = good[3].clone();
    test.outputs.clear();
    cases.push((
        test,
        PatternError::OutputCount {
            pattern: 0,
            name: "launch on capture 2".to_owned(),
            expected: 3,
            found: 0,
        },
    ));
    for (test, expected) in cases {
        let error = Stil::new(&stitched, vec![test]).expect_err("the pattern is refused");
        assert_eq!(error, StilError::Pattern(expected.clone()));
        assert_eq!(
            std::error::Error::source(&error).map(|e| e.to_string()),
            Some(expected.to_string())
        );
    }
    let mut masked = good[0].clone();
    masked.outputs = vec![DontCare; 3];
    masked.response = vec![vec![DontCare; 3], vec![DontCare; 2]];
    assert_eq!(
        Stil::new(&stitched, vec![masked]).expect_err("nothing to compare"),
        StilError::Pattern(PatternError::NothingExpected {
            pattern: 0,
            name: "idle count".to_owned()
        })
    );
    assert_eq!(
        Stil::new(&stitched, vec![]).expect_err("no pattern"),
        StilError::Pattern(PatternError::NoPatterns)
    );
    // The second pattern is checked after the first.
    let mut second = good[1].clone();
    second.load[1].pop();
    let error = Stil::new(&stitched, vec![good[0].clone(), second]).expect_err("refused");
    assert!(matches!(
        error,
        StilError::Pattern(PatternError::ChainLength {
            pattern: 1,
            chain: 1,
            ..
        })
    ));
    // A pattern name is checked before its dimensions.
    let mut named = good[0].clone();
    named.name = "bad\"name".to_owned();
    named.load[0].pop();
    assert!(matches!(
        Stil::new(&stitched, vec![named]),
        Err(StilError::Name {
            what: "pattern",
            ..
        })
    ));
    // A pattern the Verilog bench takes is one the document takes.
    assert!(dft_atpg::export::Testbench::new(&stitched, good.clone()).is_ok());
    assert!(Stil::new(&stitched, good.clone()).is_ok());
    assert_eq!(
        Stil::new(&stitched, good.clone()).unwrap().patterns(),
        &good[..]
    );
}

#[test]
fn repeated_exports_are_byte_identical() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let tests = weave_tests(&design, &stitched);
    let first = Stil::new(&stitched, tests.clone())
        .expect("the tests fit")
        .stil();
    let second = Stil::new(&stitched, tests).expect("the tests fit").stil();
    assert_eq!(first, second);
    let again = read(&first);
    assert_eq!(run(&again).len(), run(&read(&second)).len());
}

#[test]
fn a_clock_that_is_an_output_is_refused() {
    let mut builder = DesignBuilder::new("ticked");
    let clk = input(&mut builder, "clk");
    let f = builder.net("f");
    let x = builder.net("x");
    builder.add_gate(GateKind::Not, x, &[f]);
    builder.add_flip_flop("f", x, f, Clock::rising(clk), Reset::None);
    builder.add_primary_output(clk);
    let design = build(builder);
    let stitched = stitch(&design, 1);
    let test = ScanTest {
        name: "t".to_owned(),
        capture: Capture::Single,
        load: vec![vec![false]],
        pushed_out: Vec::new(),
        inputs: vec![],
        outputs: vec![Zero],
        response: vec![vec![One]],
    };
    let error = Stil::new(&stitched, vec![test]).expect_err("refused");
    assert_eq!(
        error,
        StilError::ClockOutput {
            clock: "clk".to_owned()
        }
    );
    assert!(
        error.to_string().contains("also a primary output"),
        "{error}"
    );
}

#[test]
fn a_design_with_no_primary_output_writes_no_obs_group() {
    let mut builder = DesignBuilder::new("lane");
    let clk = input(&mut builder, "clk");
    let d = input(&mut builder, "d");
    let s0 = builder.net("s0");
    builder.add_flip_flop("s0", d, s0, Clock::rising(clk), Reset::None);
    let design = build(builder);
    let stitched = stitch(&design, 1);
    let test = ScanTest {
        name: "fill".to_owned(),
        capture: Capture::Single,
        load: vec![vec![false]],
        pushed_out: Vec::new(),
        inputs: vec![true],
        outputs: vec![],
        response: vec![vec![One]],
    };
    let text = Stil::new(&stitched, vec![test])
        .expect("the test fits")
        .stil();
    assert!(!text.contains("dft_obs"), "{text}");
    assert!(!text.contains("dft_po"), "{text}");
    assert!(!text.contains("dft_io"), "{text}");
    assert!(
        text.contains("  Call \"capture\" {\n    dft_pi = 1;\n"),
        "{text}"
    );
    assert!(text.contains("  \"capture\" {\n"), "{text}");
    let document = read(&text);
    assert_eq!(document.groups.len(), 3);
    let (_, _, windows, timing) = timing(&text);
    assert_eq!(timing.shifts.len(), 2);
    assert_eq!(timing.captures.len(), 1);
    assert!(windows.iter().all(|w| w.signal == "scan_out[0]"));
    assert_eq!(
        windows.len(),
        1,
        "the final unload compares the one response bit"
    );
}
