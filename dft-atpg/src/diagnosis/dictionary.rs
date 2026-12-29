//! Precomputed fault dictionaries: the failures every fault class
//! predicts on one pattern set, stored once and scored against any number
//! of failure logs.
//!
//! # Sources
//!
//! Provenance: original construction, with its own JSON format. A
//! dictionary holds what
//! [`detection_points`](crate::sim::FaultSimulator::detection_points)
//! predicts for the fault that names each class, so a point where the
//! good or the faulty value is X is not held: a failure seen there is
//! missed, and a pass there is never extra. Log validation, what is
//! known, the counts and the ranking are the code of the
//! [module](super), so a query returns what the live diagnoser returns
//! for the same log and limit. A query and a load run no logic or fault
//! simulation.
//!
//! A [`Diagnoser`] builds a [`StuckAtDictionary`] and a
//! [`TransitionDiagnoser`] a [`TransitionDictionary`], under either launch
//! scheme.
//!
//! What a dictionary depends on and its format are documented on
//! [`StuckAtDictionary`], the public page for both.

use std::fmt::{self, Write as _};

use crate::fault::{
    Driver, FaultSite, GateKind, Netlist, ScanCellId, Sink, StuckAtFault, TransitionFault,
};
use crate::sim::LaunchScheme;

use super::{
    chunk_of, report, settle, stuck_at_classes,
    transition::{self, transition_classes},
    ChainOrder, Diagnoser, Diagnosis, FailureLog, Knowledge, Layout, LogError, Score, SetupError,
    TransitionDiagnoser, TransitionDiagnosis, UNOBSERVED_RANK,
};

/// The `schema` value of every dictionary. It names the format; a change
/// to it is a change to this value.
const SCHEMA: &str = "dft-atpg/dictionary/1";

/// The most patterns a dictionary holds. A query allocates in proportion
/// to the pattern count, so a loaded count is bounded.
pub const MAX_DICTIONARY_PATTERNS: usize = 1 << 24;

/// How much of an unexpected string an error repeats.
const EXCERPT_CHARS: usize = 48;

/// Why a dictionary could not be built or loaded.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum DictionaryError {
    /// The text is not the JSON of the format.
    Syntax {
        /// The byte offset where it stops being so.
        offset: usize,
        /// What the format has there.
        expected: &'static str,
    },
    /// The `schema` is not one this version reads.
    Schema {
        /// The start of the schema found.
        found: String,
    },
    /// The dictionary is for the other fault model.
    FaultModel {
        /// The start of the fault model found.
        found: String,
    },
    /// The transition dictionary is for another launch scheme.
    Scheme {
        /// The start of the scheme found.
        found: String,
    },
    /// The dictionary was built for a different netlist.
    NetlistMismatch,
    /// There are more patterns than [`MAX_DICTIONARY_PATTERNS`].
    TooManyPatterns {
        /// The pattern count.
        patterns: usize,
    },
    /// The chain order does not fit the netlist.
    Chains(SetupError),
    /// The dictionary does not hold one list per fault class.
    ClassCount {
        /// The classes of the netlist.
        expected: usize,
    },
    /// A word index does not come after the one before it: it repeats or
    /// is out of order.
    UnorderedEntry {
        /// The class, by index.
        class: usize,
        /// The entry, by its index in the class.
        entry: usize,
    },
    /// An entry names a word, or a pattern in a word, that the pattern
    /// set and the netlist do not have, or a pin that is not observed.
    EntryOutOfRange {
        /// The class, by index.
        class: usize,
        /// The entry, by its index in the class.
        entry: usize,
    },
}

impl fmt::Display for DictionaryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DictionaryError::Syntax { offset, expected } => {
                write!(f, "byte {offset} of the dictionary: expected {expected}")
            }
            DictionaryError::Schema { found } => {
                write!(
                    f,
                    "unknown dictionary schema {found:?}, expected {SCHEMA:?}"
                )
            }
            DictionaryError::FaultModel { found } => {
                write!(f, "the dictionary is for the fault model {found:?}")
            }
            DictionaryError::Scheme { found } => {
                write!(f, "the dictionary is for launch on {found:?}")
            }
            DictionaryError::NetlistMismatch => {
                write!(f, "the dictionary was built for a different netlist")
            }
            DictionaryError::TooManyPatterns { patterns } => write!(
                f,
                "{patterns} patterns are more than the {MAX_DICTIONARY_PATTERNS} a dictionary holds"
            ),
            DictionaryError::Chains(error) => write!(f, "{error}"),
            DictionaryError::ClassCount { expected } => write!(
                f,
                "the dictionary does not hold one list for each of the {expected} fault classes"
            ),
            DictionaryError::UnorderedEntry { class, entry } => write!(
                f,
                "entry {entry} of class {class} does not come after the one before it"
            ),
            DictionaryError::EntryOutOfRange { class, entry } => write!(
                f,
                "entry {entry} of class {class} is out of range of the patterns or observed pins"
            ),
        }
    }
}

impl std::error::Error for DictionaryError {}

/// One stored word of predictions: the word index and its lanes.
type Entry = (u64, u64);

/// What both fault models store: the chain order, the pattern count and
/// the predicted failures of every class.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Table {
    patterns: usize,
    layout: Layout,
    /// Per class, its non-zero words in ascending word order.
    predictions: Vec<Vec<Entry>>,
}

impl Table {
    /// Collects the predictions of `classes` classes: `predict` gives,
    /// for one batch, one word per observation pin class by class, and
    /// only the non-zero words of each are kept.
    fn build(
        classes: usize,
        patterns: usize,
        layout: &Layout,
        mut predict: impl FnMut(usize, &mut dyn FnMut(usize, Vec<u64>)),
    ) -> Result<Self, DictionaryError> {
        if patterns > MAX_DICTIONARY_PATTERNS {
            return Err(DictionaryError::TooManyPatterns { patterns });
        }
        let pins = layout.ranks.len() as u64;
        let mut predictions = vec![Vec::new(); classes];
        for batch in 0..patterns.div_ceil(64) {
            predict(batch, &mut |class, points| {
                for (pin, lanes) in points.into_iter().enumerate() {
                    if lanes != 0 && layout.ranks[pin] != UNOBSERVED_RANK {
                        let word = batch as u64 * pins + pin as u64;
                        predictions[class].push((word, lanes));
                    }
                }
            });
        }
        Ok(Self {
            patterns,
            layout: layout.clone(),
            predictions,
        })
    }

    /// Scores every class on the known points of `log`.
    fn scores(&self, log: &FailureLog) -> Result<(Knowledge<'_>, Vec<Score>), LogError> {
        let knowledge = self.layout.knowledge(self.patterns, log)?;
        let pins = self.layout.ranks.len() as u64;
        let mut scores = vec![Score::default(); self.predictions.len()];
        for (score, entries) in scores.iter_mut().zip(&self.predictions) {
            for &(word, lanes) in entries {
                // Stored entries have a valid batch and pin, which both fit
                // in usize even when the combined word index does not.
                let (batch, pin) = ((word / pins) as usize, (word % pins) as usize);
                let predicted = lanes & knowledge.known(batch, pin);
                if predicted != 0 {
                    score.tally(predicted, knowledge.seen(batch, pin));
                }
            }
        }
        settle(&mut scores, log.failures.len());
        Ok((knowledge, scores))
    }

    /// Writes the dictionary: the members every model has, after those of
    /// `model`.
    fn json(&self, model: &str, netlist: u128) -> String {
        let outputs = self.layout.outputs;
        let chains: Vec<String> = self
            .layout
            .chains
            .iter()
            .map(|pins| list(pins.iter().map(|&pin| (pin - outputs).to_string())))
            .collect();
        let mut json = format!(
            "{{\n  \"schema\": \"{SCHEMA}\",\n{model}  \"netlist\": \"{netlist:032x}\",\n  \"patterns\": {},\n  \"chains\": {},\n  \"classes\": [",
            self.patterns,
            list(chains.into_iter()),
        );
        for (class, entries) in self.predictions.iter().enumerate() {
            let comma = if class == 0 { "" } else { "," };
            let entries = list(
                entries
                    .iter()
                    .map(|&(word, lanes)| format!("[{word}, \"{lanes:x}\"]")),
            );
            write!(json, "{comma}\n    {entries}").expect("writing to a `String` cannot fail");
        }
        json.push_str("\n  ]\n}\n");
        json
    }

    /// Reads the members after `netlist`, for `netlist` with `classes`
    /// fault classes.
    fn read(
        reader: &mut Reader<'_>,
        netlist: &Netlist,
        classes: usize,
    ) -> Result<Self, DictionaryError> {
        reader.member("patterns")?;
        let patterns = reader.number()?;
        if patterns > MAX_DICTIONARY_PATTERNS {
            return Err(DictionaryError::TooManyPatterns { patterns });
        }
        reader.punctuation(b',', "`,`")?;

        reader.member("chains")?;
        let mut chains = Vec::new();
        reader.list(|reader, _| {
            let mut cells = Vec::new();
            reader.list(|reader, _| {
                let offset = reader.offset;
                let cell = u32::try_from(reader.number::<u64>()?).map_err(|_| {
                    DictionaryError::Syntax {
                        offset,
                        expected: "a scan cell number",
                    }
                })?;
                cells.push(ScanCellId(cell));
                Ok(())
            })?;
            chains.push(cells);
            Ok(())
        })?;
        let layout =
            Layout::new(netlist, &ChainOrder::new(chains)).map_err(DictionaryError::Chains)?;
        reader.punctuation(b',', "`,`")?;

        reader.member("classes")?;
        let pins = layout.ranks.len() as u64;
        let batches = patterns.div_ceil(64) as u64;
        // Pin IDs are u32 and the pattern limit allows at most 2^18 batches.
        let words = batches * pins;
        // The lanes of the last batch that hold a pattern.
        let tail = u64::MAX >> ((64 - patterns % 64) % 64);
        let mut predictions = Vec::new();
        reader.list(|reader, class| {
            if class >= classes {
                return Err(DictionaryError::ClassCount { expected: classes });
            }
            let mut entries: Vec<Entry> = Vec::new();
            reader.list(|reader, entry| {
                reader.punctuation(b'[', "`[`")?;
                let word = reader.number()?;
                reader.punctuation(b',', "`,`")?;
                let lanes = reader.lanes()?;
                reader.punctuation(b']', "`]`")?;
                if entries.last().is_some_and(|&(before, _)| before >= word) {
                    return Err(DictionaryError::UnorderedEntry { class, entry });
                }
                // The word bound ensures the batch exists and pins is nonzero.
                // The remainder is below pins, which comes from the layout.
                if word >= words
                    || layout.ranks[(word % pins) as usize] == UNOBSERVED_RANK
                    || (word / pins == batches - 1 && lanes & !tail != 0)
                {
                    return Err(DictionaryError::EntryOutOfRange { class, entry });
                }
                entries.push((word, lanes));
                Ok(())
            })?;
            predictions.push(entries);
            Ok(())
        })?;
        if predictions.len() != classes {
            return Err(DictionaryError::ClassCount { expected: classes });
        }
        reader.punctuation(b'}', "`}`")?;
        reader.end()?;
        Ok(Self {
            patterns,
            layout,
            predictions,
        })
    }
}

/// Returns `items` as a JSON array on one line.
fn list(items: impl Iterator<Item = String>) -> String {
    format!("[{}]", items.collect::<Vec<_>>().join(", "))
}

/// The stuck-at predictions of one netlist on one pattern set.
///
/// Built by [`Diagnoser::dictionary`] or loaded by
/// [`from_json`](Self::from_json). See the [module](super) for diagnosis.
/// What follows holds for a [`TransitionDictionary`] too.
///
/// # What a dictionary depends on
///
/// The netlist, the chain order, the pattern set and, for transition
/// faults, the launch scheme (and for launch on shift the chain map).
/// Loading binds a dictionary to a [`Netlist`] and rejects one that
/// differs in any net, gate, pin, scan cell, port or fault class from the
/// netlist it was built for. The netlist check is a consistency check and
/// not an authentication: nothing detects an edit of the stored
/// predictions. The patterns are not stored. A log names them by index,
/// so it must come from the pattern set the dictionary was built for.
///
/// # The format
///
/// One JSON object with these members in this order, which is also the
/// only order accepted. White space between tokens is free.
///
/// | Member | Value |
/// |---|---|
/// | `schema` | `"dft-atpg/dictionary/1"` |
/// | `fault_model` | `"stuck_at"` or `"transition"` |
/// | `launch` | `"capture"` or `"shift"`; transition only |
/// | `netlist` | 32 hex digits that identify the netlist and its classes |
/// | `patterns` | the number of patterns, at most [`MAX_DICTIONARY_PATTERNS`] |
/// | `chains` | the chain order: per chain, the scan cells by number |
/// | `classes` | per fault class, in class order, its predicted failures |
///
/// The predicted failures of a class are bit-packed, sparse entries
/// `[word, "lanes"]`. With `pins` observation pins (the order of
/// [`Netlist::combinational_outputs`]), word `batch * pins + pin` holds
/// patterns `64 * batch` to `64 * batch + 63` at `pin`, and bit `i` of
/// `lanes`, a lower-case hex string, says the class predicts a failure on
/// pattern `64 * batch + i`. Words ascend strictly and no entry is zero.
/// Word indices are unsigned 64-bit integers. A pin the chain order does
/// not observe holds no entry.
///
/// ```
/// use dft_atpg::diagnosis::{
///     ChainOrder, Diagnoser, Failure, FailureLog, Observation, StuckAtDictionary,
/// };
/// use dft_atpg::fault::{GateKind, NetlistBuilder};
/// use dft_atpg::sim::{Pattern, Tri};
///
/// let mut builder = NetlistBuilder::new();
/// let (a, y) = (builder.net("a"), builder.net("y"));
/// builder.add_primary_input(a);
/// builder.add_gate(GateKind::Not, y, &[a]);
/// builder.add_primary_output(y);
/// let netlist = builder.build()?;
///
/// let patterns = [Pattern::new([Tri::Zero]), Pattern::new([Tri::One])];
/// let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none())?;
/// let saved = diagnoser.dictionary()?.json();
///
/// let dictionary = StuckAtDictionary::from_json(&saved, &netlist)?;
/// let log = FailureLog {
///     applied: vec![0, 1],
///     failures: vec![Failure { pattern: 0, observation: Observation::Output { index: 0 } }],
///     cut_after: None,
/// };
/// assert_eq!(dictionary.diagnose(&log, 8)?.json(), diagnoser.diagnose(&log, 8)?.json());
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Clone, Debug)]
pub struct StuckAtDictionary<'a> {
    netlist: &'a Netlist,
    classes: Vec<(StuckAtFault, Vec<StuckAtFault>)>,
    table: Table,
}

impl<'a> StuckAtDictionary<'a> {
    /// Loads a dictionary that [`json`](Self::json) wrote for `netlist`.
    ///
    /// # Errors
    ///
    /// Returns the first [`DictionaryError`] in the order of the members.
    pub fn from_json(text: &str, netlist: &'a Netlist) -> Result<Self, DictionaryError> {
        let mut reader = Reader::open(text, "stuck_at")?;
        let classes = stuck_at_classes(netlist);
        reader.netlist(digest(netlist, classes.iter().map(stuck_at_code)))?;
        let table = Table::read(&mut reader, netlist, classes.len())?;
        Ok(Self {
            netlist,
            classes,
            table,
        })
    }

    /// Returns the dictionary as JSON. The same dictionary gives the same
    /// text.
    pub fn json(&self) -> String {
        let netlist = digest(self.netlist, self.classes.iter().map(stuck_at_code));
        self.table
            .json("  \"fault_model\": \"stuck_at\",\n", netlist)
    }

    /// Returns the netlist the dictionary is bound to.
    pub fn netlist(&self) -> &'a Netlist {
        self.netlist
    }

    /// Returns how many patterns the dictionary covers.
    pub fn patterns(&self) -> usize {
        self.table.patterns
    }

    /// Scores every class on `log` and ranks the candidates, as
    /// [`Diagnoser::diagnose`] does, from the stored predictions.
    ///
    /// # Errors
    ///
    /// Returns the [`LogError`] that [`Diagnoser::diagnose`] returns.
    pub fn diagnose(&self, log: &FailureLog, limit: usize) -> Result<Diagnosis<'a>, LogError> {
        let (knowledge, scores) = self.table.scores(log)?;
        Ok(report(
            self.netlist,
            &self.classes,
            log,
            &knowledge,
            &scores,
            limit,
        ))
    }
}

/// The transition predictions of one netlist on one at-speed test set,
/// launched on capture or on shift.
///
/// Built by [`TransitionDiagnoser::dictionary`] or loaded by
/// [`from_json`](Self::from_json). [`StuckAtDictionary`] documents what a
/// dictionary depends on and its format.
#[derive(Clone, Debug)]
pub struct TransitionDictionary<'a> {
    netlist: &'a Netlist,
    scheme: LaunchScheme,
    classes: Vec<(TransitionFault, Vec<TransitionFault>)>,
    table: Table,
}

impl<'a> TransitionDictionary<'a> {
    /// Loads a dictionary that [`json`](Self::json) wrote for `netlist`
    /// and tests launched under `scheme`. For launch on shift, `netlist`
    /// is that of the design.
    ///
    /// # Errors
    ///
    /// Returns the first [`DictionaryError`] in the order of the members.
    pub fn from_json(
        text: &str,
        netlist: &'a Netlist,
        scheme: LaunchScheme,
    ) -> Result<Self, DictionaryError> {
        let mut reader = Reader::open(text, "transition")?;
        reader.member("launch")?;
        let found = reader.string()?;
        if found != scheme.name() {
            return Err(DictionaryError::Scheme {
                found: excerpt(found),
            });
        }
        reader.punctuation(b',', "`,`")?;
        let classes = transition_classes(netlist);
        reader.netlist(digest(netlist, classes.iter().map(transition_code)))?;
        let table = Table::read(&mut reader, netlist, classes.len())?;
        Ok(Self {
            netlist,
            scheme,
            classes,
            table,
        })
    }

    /// Returns the dictionary as JSON. The same dictionary gives the same
    /// text.
    pub fn json(&self) -> String {
        let netlist = digest(self.netlist, self.classes.iter().map(transition_code));
        let model = format!(
            "  \"fault_model\": \"transition\",\n  \"launch\": \"{}\",\n",
            self.scheme.name()
        );
        self.table.json(&model, netlist)
    }

    /// Returns the netlist the dictionary is bound to.
    pub fn netlist(&self) -> &'a Netlist {
        self.netlist
    }

    /// Returns how the tests launch their faults.
    pub fn scheme(&self) -> LaunchScheme {
        self.scheme
    }

    /// Returns how many tests the dictionary covers.
    pub fn patterns(&self) -> usize {
        self.table.patterns
    }

    /// Scores every class on `log` and ranks the candidates, as
    /// [`TransitionDiagnoser::diagnose`] does, from the stored
    /// predictions.
    ///
    /// # Errors
    ///
    /// Returns the [`LogError`] that [`TransitionDiagnoser::diagnose`]
    /// returns.
    pub fn diagnose(
        &self,
        log: &FailureLog,
        limit: usize,
    ) -> Result<TransitionDiagnosis<'a>, LogError> {
        let (knowledge, scores) = self.table.scores(log)?;
        Ok(transition::report(
            self.netlist,
            self.scheme,
            &self.classes,
            log,
            &knowledge,
            &scores,
            limit,
        ))
    }
}

impl<'a> Diagnoser<'a> {
    /// Simulates every class once over all the patterns and returns the
    /// predictions as a [`StuckAtDictionary`].
    ///
    /// # Errors
    ///
    /// Returns [`DictionaryError::TooManyPatterns`] for a pattern set
    /// longer than [`MAX_DICTIONARY_PATTERNS`].
    pub fn dictionary(&mut self) -> Result<StuckAtDictionary<'a>, DictionaryError> {
        let Self {
            simulator,
            patterns,
            classes,
            layout,
        } = self;
        let table = Table::build(classes.len(), patterns.len(), layout, |batch, take| {
            simulator
                .simulate(chunk_of(patterns, batch))
                .expect("the patterns were checked when the diagnoser was built");
            for (class, &(fault, _)) in classes.iter().enumerate() {
                take(class, simulator.detection_points(fault));
            }
        })?;
        Ok(StuckAtDictionary {
            netlist: simulator.netlist(),
            classes: classes.clone(),
            table,
        })
    }
}

impl<'a> TransitionDiagnoser<'a> {
    /// Simulates every class once over all the tests and returns the
    /// predictions as a [`TransitionDictionary`].
    ///
    /// # Errors
    ///
    /// Returns [`DictionaryError::TooManyPatterns`] for a test set longer
    /// than [`MAX_DICTIONARY_PATTERNS`].
    pub fn dictionary(&mut self) -> Result<TransitionDictionary<'a>, DictionaryError> {
        let (netlist, scheme) = (self.netlist(), self.scheme());
        let Self {
            frames,
            classes,
            layout,
        } = self;
        let table = Table::build(classes.len(), frames.len(), layout, |batch, take| {
            frames.points(batch, classes.iter().map(|&(fault, _)| fault), take)
        })?;
        Ok(TransitionDictionary {
            netlist,
            scheme,
            classes: classes.clone(),
            table,
        })
    }
}

/// A fault as two numbers for the netlist digest: its site and its value.
fn fault_code(site: FaultSite, value: bool) -> [u64; 2] {
    let site = match site {
        FaultSite::Stem(net) => u64::from(net.0) << 1,
        FaultSite::Pin(pin) => u64::from(pin.0) << 1 | 1,
    };
    [site, u64::from(value)]
}

/// The raw faults of one stuck-at class, for the netlist digest.
fn stuck_at_code((_, faults): &(StuckAtFault, Vec<StuckAtFault>)) -> Vec<[u64; 2]> {
    faults
        .iter()
        .map(|fault| fault_code(fault.site, fault.stuck_at))
        .collect()
}

/// The raw faults of one transition class, for the netlist digest.
fn transition_code((_, faults): &(TransitionFault, Vec<TransitionFault>)) -> Vec<[u64; 2]> {
    faults
        .iter()
        .map(|fault| {
            let rise = fault.transition == crate::fault::Transition::SlowToRise;
            fault_code(fault.site, rise)
        })
        .collect()
}

/// The 128-bit FNV-1a hash, fed length-prefixed values so that no two
/// structures give one byte stream.
struct Fnv(u128);

impl Fnv {
    fn bytes(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.0 =
                (self.0 ^ u128::from(byte)).wrapping_mul(0x0000_0000_0100_0000_0000_0000_0000_013b);
        }
    }

    fn number(&mut self, number: u64) {
        self.bytes(&number.to_le_bytes());
    }

    fn text(&mut self, text: &str) {
        self.number(text.len() as u64);
        self.bytes(text.as_bytes());
    }
}

/// The text of a net driver in the v1 netlist digest. Saved dictionaries
/// depend on it, so it changes only with [`SCHEMA`].
fn driver_tag(driver: Driver) -> String {
    match driver {
        Driver::PrimaryInput(index) => format!("primary input {index}"),
        Driver::PseudoPrimaryInput(cell) => format!("the output of scan cell {}", cell.0),
        Driver::Gate(gate) => format!("the output of gate {}", gate.0),
    }
}

/// The text of a gate kind in the v1 netlist digest, fixed as
/// [`driver_tag`] is.
fn gate_tag(kind: GateKind) -> &'static str {
    match kind {
        GateKind::Buf => "Buf",
        GateKind::Not => "Not",
        GateKind::And => "And",
        GateKind::Nand => "Nand",
        GateKind::Or => "Or",
        GateKind::Nor => "Nor",
        GateKind::Xor => "Xor",
        GateKind::Xnor => "Xnor",
        GateKind::Mux => "Mux",
        GateKind::Tie0 => "Tie0",
        GateKind::Tie1 => "Tie1",
    }
}

/// Identifies `netlist` and its fault `classes`: what the stored
/// predictions are indexed by and what a diagnosis names.
fn digest(netlist: &Netlist, classes: impl ExactSizeIterator<Item = Vec<[u64; 2]>>) -> u128 {
    let mut hash = Fnv(0x6c62_272e_07bb_0142_62b8_2175_6295_c58d);
    hash.number(netlist.num_nets() as u64);
    for net in netlist.nets() {
        hash.text(netlist.net_name(net));
        hash.text(&driver_tag(netlist.driver(net)));
    }
    hash.number(netlist.num_gates() as u64);
    for gate in netlist.gates() {
        let gate = netlist.gate(gate);
        hash.text(gate_tag(gate.kind()));
        hash.number(u64::from(gate.output().0));
    }
    hash.number(netlist.num_pins() as u64);
    for pin in netlist.pins() {
        let pin = netlist.pin(pin);
        hash.number(u64::from(pin.net.0));
        let (kind, index, position) = match pin.sink {
            Sink::GateInput { gate, position } => (0, gate.0, position),
            Sink::PrimaryOutput(index) => (1, index, 0),
            Sink::PseudoPrimaryOutput(cell) => (2, cell.0, 0),
        };
        for value in [kind, index, position] {
            hash.number(u64::from(value));
        }
    }
    hash.number(classes.len() as u64);
    for class in classes {
        hash.number(class.len() as u64);
        for value in class.into_iter().flatten() {
            hash.number(value);
        }
    }
    hash.0
}

/// Returns the start of `found`, for an error message.
fn excerpt(found: &str) -> String {
    found.chars().take(EXCERPT_CHARS).collect()
}

/// A reader of the one shape of JSON the format has. It never recurses,
/// and what it allocates is in proportion to the text.
struct Reader<'t> {
    text: &'t str,
    offset: usize,
}

impl<'t> Reader<'t> {
    /// Reads the members that say what the dictionary is, up to the fault
    /// model `model`.
    fn open(text: &'t str, model: &str) -> Result<Self, DictionaryError> {
        let mut reader = Self { text, offset: 0 };
        reader.punctuation(b'{', "`{`")?;
        reader.member("schema")?;
        let found = reader.string()?;
        if found != SCHEMA {
            return Err(DictionaryError::Schema {
                found: excerpt(found),
            });
        }
        reader.punctuation(b',', "`,`")?;
        reader.member("fault_model")?;
        let found = reader.string()?;
        if found != model {
            return Err(DictionaryError::FaultModel {
                found: excerpt(found),
            });
        }
        reader.punctuation(b',', "`,`")?;
        Ok(reader)
    }

    /// Reads the `netlist` member, which must be `digest`, and its comma.
    fn netlist(&mut self, digest: u128) -> Result<(), DictionaryError> {
        self.member("netlist")?;
        if self.string()? != format!("{digest:032x}") {
            return Err(DictionaryError::NetlistMismatch);
        }
        self.punctuation(b',', "`,`")
    }

    fn error<T>(&self, expected: &'static str) -> Result<T, DictionaryError> {
        Err(DictionaryError::Syntax {
            offset: self.offset,
            expected,
        })
    }

    /// Skips white space and returns the next byte, without taking it.
    fn peek(&mut self) -> Option<u8> {
        let bytes = self.text.as_bytes();
        while matches!(bytes.get(self.offset), Some(b' ' | b'\n' | b'\r' | b'\t')) {
            self.offset += 1;
        }
        bytes.get(self.offset).copied()
    }

    fn punctuation(&mut self, byte: u8, expected: &'static str) -> Result<(), DictionaryError> {
        if self.peek() != Some(byte) {
            return self.error(expected);
        }
        self.offset += 1;
        Ok(())
    }

    /// Reads a string with no escape, which is every string of the format.
    fn string(&mut self) -> Result<&'t str, DictionaryError> {
        self.punctuation(b'"', "a string")?;
        let text: &'t str = self.text;
        let rest = &text[self.offset..];
        let Some(length) = rest.find(['"', '\\']) else {
            return self.error("the end of a string");
        };
        if rest.as_bytes()[length] != b'"' {
            return self.error("a string without escapes");
        }
        self.offset += length + 1;
        Ok(&rest[..length])
    }

    /// Reads the name and colon of the member `name`.
    fn member(&mut self, name: &'static str) -> Result<(), DictionaryError> {
        self.peek();
        let offset = self.offset;
        if self.string()? != name {
            return Err(DictionaryError::Syntax {
                offset,
                expected: name,
            });
        }
        self.punctuation(b':', "`:`")
    }

    /// Reads a non-negative integer without a leading zero.
    fn number<T: std::str::FromStr>(&mut self) -> Result<T, DictionaryError> {
        self.peek();
        let rest = &self.text.as_bytes()[self.offset..];
        let length = rest.iter().take_while(|byte| byte.is_ascii_digit()).count();
        if length == 0 || (length > 1 && rest[0] == b'0') {
            return self.error("a non-negative integer");
        }
        let Ok(number) = self.text[self.offset..self.offset + length].parse() else {
            return self.error("a smaller integer");
        };
        self.offset += length;
        Ok(number)
    }

    /// Reads the non-zero lanes of an entry: a lower-case hex string
    /// without a leading zero.
    fn lanes(&mut self) -> Result<u64, DictionaryError> {
        self.peek();
        let offset = self.offset;
        let digits = self.string()?;
        let canonical = !digits.starts_with('0')
            && digits
                .bytes()
                .all(|byte| matches!(byte, b'0'..=b'9' | b'a'..=b'f'));
        match u64::from_str_radix(digits, 16) {
            Ok(lanes) if canonical => Ok(lanes),
            _ => Err(DictionaryError::Syntax {
                offset,
                expected: "non-zero lanes as a lower-case hex string",
            }),
        }
    }

    /// Reads an array, `item` reading the element at each index.
    fn list(
        &mut self,
        mut item: impl FnMut(&mut Self, usize) -> Result<(), DictionaryError>,
    ) -> Result<(), DictionaryError> {
        self.punctuation(b'[', "`[`")?;
        if self.peek() == Some(b']') {
            self.offset += 1;
            return Ok(());
        }
        let mut index = 0;
        loop {
            item(self, index)?;
            index += 1;
            match self.peek() {
                Some(b',') => self.offset += 1,
                Some(b']') => {
                    self.offset += 1;
                    return Ok(());
                }
                _ => return self.error("`,` or `]`"),
            }
        }
    }

    /// Checks that nothing but white space is left.
    fn end(&mut self) -> Result<(), DictionaryError> {
        match self.peek() {
            None => Ok(()),
            Some(_) => self.error("the end of the text"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn building_sparse_predictions_keeps_word_indices_above_u32_max() {
        let pins = 16_385;
        let layout = Layout {
            outputs: pins,
            observed: pins,
            chains: vec![],
            ranks: (0..pins).collect(),
        };
        let last_batch = MAX_DICTIONARY_PATTERNS / 64 - 1;
        let table = Table::build(1, MAX_DICTIONARY_PATTERNS, &layout, |batch, take| {
            if batch == last_batch {
                let mut points = vec![0; pins];
                points[pins - 1] = 1 << 63;
                take(0, points);
            }
        })
        .unwrap();

        // 2^18 batches of 16,385 pins, less one for the final word.
        let word = (1u64 << 32) + (1u64 << 18) - 1;
        assert_eq!(table.predictions[0], [(word, 1 << 63)]);
    }
}
