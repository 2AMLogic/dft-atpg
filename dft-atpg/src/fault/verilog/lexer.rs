//! A one-token cursor over the lexical subset of IEEE 1364-2005 clause 3.

use super::VerilogError;
use crate::verilog_name::{is_identifier, is_keyword};

pub(super) struct Tokens<'a> {
    source: &'a str,
    rest: &'a str,
    pub current: &'a str,
}

impl<'a> Tokens<'a> {
    pub fn new(source: &'a str) -> Result<Self, VerilogError> {
        let mut tokens = Self {
            source,
            rest: source,
            current: "",
        };
        tokens.advance()?;
        Ok(tokens)
    }

    pub fn error(&self, message: impl Into<String>) -> VerilogError {
        let offset = self.source.len() - self.rest.len() - self.current.len();
        let before = &self.source[..offset];
        VerilogError::Syntax {
            line: 1 + before.matches(['\r', '\n']).count() - before.matches("\r\n").count(),
            column: before.rsplit(['\r', '\n']).next().unwrap_or("").len() + 1,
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

    pub fn peek_name(&self) -> Result<&'a str, VerilogError> {
        let name = if let Some(escaped) = self.current.strip_prefix('\\') {
            if escaped.is_empty()
                || !escaped
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'$'))
            {
                return Err(self.error("unsupported escaped identifier"));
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
}
