//! A one-token cursor over the lexical subset of IEEE 1364-2005 clause 3.

use super::VerilogError;
use crate::verilog_name::{is_identifier, is_keyword};

pub(super) struct Tokens<'a> {
    source: &'a str,
    rest: &'a str,
    pub current: &'a str,
}

/// One token of the lexical subset and where it begins in the source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VerilogToken<'a> {
    /// The token as written, without the white space and comments around
    /// it. An escaped identifier keeps its backslash.
    pub text: &'a str,
    /// The offset of the first byte of `text`.
    pub offset: usize,
    /// The one-based line of that byte. A newline, a carriage return and a
    /// carriage return followed by a newline each end one line.
    pub line: usize,
    /// The one-based byte column of that byte within its line.
    pub column: usize,
}

/// Splits `source` into every token, in order, without the white space and
/// the comments. Each token is as [`parse_verilog`](super::parse_verilog)
/// reads it, and a source the lexer cannot read gives the same error.
pub fn tokenize_verilog(source: &str) -> Result<Vec<VerilogToken<'_>>, VerilogError> {
    let mut tokens = Tokens::new(source)?;
    let mut result = Vec::new();
    // The line and column of the token that begins at byte `at`.
    let (mut at, mut line, mut column) = (0, 1, 1);
    while !tokens.current.is_empty() {
        let offset = tokens.offset();
        let (ended, tail) = line_ends(&source[at..offset]);
        line += ended;
        column = if ended == 0 { column + tail } else { tail + 1 };
        result.push(VerilogToken {
            text: tokens.current,
            offset,
            line,
            column,
        });
        at = offset;
        tokens.advance()?;
    }
    Ok(result)
}

/// Returns how many lines `text` ends and how many bytes follow the end of
/// its last line. A newline, a carriage return and a carriage return
/// followed by a newline each end one line.
fn line_ends(text: &str) -> (usize, usize) {
    (
        text.matches(['\r', '\n']).count() - text.matches("\r\n").count(),
        text.rsplit(['\r', '\n']).next().unwrap_or("").len(),
    )
}

/// A sized integer constant of IEEE 1364-2005 3.5.1 whose every bit is 0
/// or 1.
pub(super) struct Constant {
    /// The size written before the base, in bits.
    pub size: u32,
    /// How many bits one stored digit holds: 1, 3 or 4.
    digit_bits: u32,
    /// The digits, least significant first. A decimal value is stored in
    /// binary.
    digits: Vec<u8>,
}

impl Constant {
    /// Returns bit `index`, counted from the least significant. The bits
    /// above the written digits are 0, because 3.5.1 pads a number shorter
    /// than its size on the left with zeros.
    pub fn bit(&self, index: u32) -> bool {
        self.digits
            .get((index / self.digit_bits) as usize)
            .is_some_and(|digit| digit >> (index % self.digit_bits) & 1 == 1)
    }
}

impl<'a> Tokens<'a> {
    pub fn new(source: &'a str) -> Result<Self, VerilogError> {
        if source.len() > 16 * 1024 * 1024 {
            return Err(VerilogError::Syntax {
                line: 1,
                column: 1,
                message: "module source exceeds 16 MiB".into(),
            });
        }
        let mut tokens = Self {
            source,
            rest: source,
            current: "",
        };
        tokens.advance()?;
        Ok(tokens)
    }

    /// Returns the byte offset of the current token, which
    /// [`error_at`](Self::error_at) turns back into a line and column
    /// after the cursor has moved on.
    pub fn offset(&self) -> usize {
        self.source.len() - self.rest.len() - self.current.len()
    }

    pub fn error(&self, message: impl Into<String>) -> VerilogError {
        self.error_at(self.offset(), message)
    }

    /// Reports `message` at the token that began at byte `offset`.
    pub fn error_at(&self, offset: usize, message: impl Into<String>) -> VerilogError {
        let (ended, tail) = line_ends(&self.source[..offset]);
        VerilogError::Syntax {
            line: 1 + ended,
            column: 1 + tail,
            message: message.into(),
        }
    }

    pub fn advance(&mut self) -> Result<(), VerilogError> {
        loop {
            self.rest = self.rest.trim_ascii_start();
            if let Some(comment) = self.rest.strip_prefix("//") {
                self.rest = comment
                    .split_once(['\r', '\n'])
                    .map_or("", |(_, tail)| tail);
            } else if let Some(comment) = self.rest.strip_prefix("/*") {
                self.current = "";
                let Some((_, tail)) = comment.split_once("*/") else {
                    return Err(self.error("unterminated block comment"));
                };
                self.rest = tail;
            } else {
                break;
            }
        }
        let is_word = |c: char| c.is_ascii_alphanumeric() || matches!(c, '_' | '$' | '\'');
        let length = match self.rest.chars().next() {
            None => 0,
            Some('\\') => self
                .rest
                .find(|c: char| c.is_ascii_whitespace())
                .unwrap_or(self.rest.len()),
            // A number may also hold `?`, which 3.5.1 reads as a z digit.
            Some(c) if c.is_ascii_digit() || c == '\'' => self
                .rest
                .find(|c| !is_word(c) && c != '?')
                .unwrap_or(self.rest.len()),
            Some(c) if is_word(c) => self.rest.find(|c| !is_word(c)).unwrap_or(self.rest.len()),
            Some(c) => c.len_utf8(),
        };
        (self.current, self.rest) = self.rest.split_at(length);
        Ok(())
    }

    pub fn eat(&mut self, token: &str) -> Result<bool, VerilogError> {
        if self.current != token {
            return Ok(false);
        }
        self.advance()?;
        Ok(true)
    }

    pub fn expect(&mut self, token: &str) -> Result<(), VerilogError> {
        if self.eat(token)? {
            Ok(())
        } else {
            Err(self.error(format!("expected `{token}`")))
        }
    }

    pub fn name(&mut self) -> Result<&'a str, VerilogError> {
        let name = self.peek_name()?;
        self.advance()?;
        Ok(name)
    }

    /// Returns the current token as a name. An escaped identifier (3.7.1)
    /// loses its backslash, which is not part of the name, and may hold any
    /// printable ASCII character other than a blank.
    pub fn peek_name(&self) -> Result<&'a str, VerilogError> {
        let name = if let Some(escaped) = self.current.strip_prefix('\\') {
            if escaped.is_empty() {
                return Err(self.error("escaped identifier has no characters"));
            }
            if !escaped.bytes().all(|byte| byte.is_ascii_graphic()) {
                return Err(
                    self.error("escaped identifier holds a character outside printable ASCII")
                );
            }
            escaped
        } else {
            if !is_identifier(self.current) || is_keyword(self.current) {
                return Err(self.error("expected an identifier"));
            }
            self.current
        };
        if name.len() > 256 {
            return Err(self.error("identifier exceeds 256 bytes"));
        }
        Ok(name)
    }

    pub fn index(&mut self) -> Result<u32, VerilogError> {
        let value = self
            .current
            .parse()
            .map_err(|_| self.error("expected a nonnegative 32-bit decimal index"))?;
        self.advance()?;
        Ok(value)
    }

    /// Reads a constant written as one token: a nonzero decimal size, an
    /// apostrophe, a base letter and the digits, as in `4'ha` (3.5.1).
    ///
    /// The value must fit the size, where 3.5.1 would drop the bits beyond
    /// it, and an x, z or `?` digit is an error. No message repeats the
    /// token, whose length only the source limit bounds.
    pub fn constant(&mut self) -> Result<Constant, VerilogError> {
        let Some((size, number)) = self
            .current
            .split_once('\'')
            .filter(|(size, _)| !size.is_empty())
        else {
            return Err(self.error("expected a net or a sized constant such as `4'ha`"));
        };
        let size = size
            .chars()
            .filter(|&digit| digit != '_')
            .try_fold(0u32, |size, digit| {
                size.checked_mul(10)?.checked_add(digit.to_digit(10)?)
            })
            .filter(|&size| size > 0)
            .ok_or_else(|| {
                self.error("constant size must be a decimal count from 1 to 4294967295")
            })?;
        let mut digits = number.chars();
        let (radix, digit_bits, base) = match digits.next().map(|base| base.to_ascii_lowercase()) {
            Some('b') => (2, 1, "a binary"),
            Some('o') => (8, 3, "an octal"),
            Some('d') => (10, 1, "a decimal"),
            Some('h') => (16, 4, "a hexadecimal"),
            _ => return Err(self.error("constant base must be `b`, `o`, `d` or `h`")),
        };
        let unknown = |digit: &str| {
            self.error(format!(
                "constant has {digit} digit; every bit must be 0 or 1"
            ))
        };
        // Most significant first, as written.
        let mut values = Vec::new();
        for (place, digit) in digits.enumerate() {
            match digit {
                '_' if place > 0 => {}
                'x' | 'X' => return Err(unknown("an `x`")),
                'z' | 'Z' | '?' => return Err(unknown("a `z`")),
                _ => values.push(
                    digit
                        .to_digit(radix)
                        .ok_or_else(|| self.error(format!("`{digit}` is not {base} digit")))?
                        as u8,
                ),
            }
        }
        if values.is_empty() {
            return Err(self.error("constant has no digits"));
        }
        if radix == 10 {
            let value = values
                .iter()
                .try_fold(0u128, |value, &digit| {
                    value.checked_mul(10)?.checked_add(u128::from(digit))
                })
                .ok_or_else(|| self.error("decimal constant exceeds 128 bits"))?;
            values = (0..u128::BITS - value.leading_zeros())
                .map(|place| (value >> place & 1) as u8)
                .collect();
        } else {
            values.reverse();
        }
        let needed = values
            .iter()
            .rposition(|&digit| digit != 0)
            .map_or(0, |top| {
                top as u64 * u64::from(digit_bits)
                    + u64::from(u8::BITS - values[top].leading_zeros())
            });
        if needed > u64::from(size) {
            return Err(self.error(format!(
                "constant needs {needed} bits but its size is {size}"
            )));
        }
        self.advance()?;
        Ok(Constant {
            size,
            digit_bits,
            digits: values,
        })
    }
}
