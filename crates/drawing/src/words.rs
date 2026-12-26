//! The words a drawing writes itself, in its language.

use coreshape::error::{Error, Result};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Language {
    #[default]
    English,
    German,
}

/// A view's kind of label, and the title block's fields.
pub(crate) struct Words {
    pub section: &'static str,
    pub detail: &'static str,
    pub view: &'static str,
    pub flat: &'static str,
    /// Which way a bend goes.
    pub up: &'static str,
    pub down: &'static str,
    pub drawn_by: &'static str,
    pub date: &'static str,
    pub sheet: &'static str,
    pub revision: &'static str,
    pub part: &'static str,
    pub material: &'static str,
    pub scale: &'static str,
    pub units: &'static str,
    pub number: &'static str,
    pub company: &'static str,
}

impl Language {
    /// `en` or `de`.
    pub fn parse(code: &str) -> Result<Language> {
        match code {
            "en" => Ok(Language::English),
            "de" => Ok(Language::German),
            other => Err(Error::InvalidInput(format!("unknown language \"{other}\"; expected en or de"))),
        }
    }

    pub fn code(self) -> &'static str {
        match self {
            Language::English => "en",
            Language::German => "de",
        }
    }

    /// A number, or a text that is one but for its signs, with this language's decimal mark: a comma in German, as ISO 129 has it.
    pub(crate) fn number(self, text: String) -> String {
        match self {
            Language::English => text,
            Language::German => text.replace('.', ","),
        }
    }

    pub(crate) fn words(self) -> Words {
        match self {
            Language::English => Words {
                section: "SECTION",
                detail: "DETAIL",
                view: "VIEW",
                flat: "FLAT PATTERN",
                up: "UP",
                down: "DOWN",
                drawn_by: "DRAWN BY",
                date: "DATE",
                sheet: "SHEET",
                revision: "REVISION",
                part: "PART",
                material: "MATERIAL",
                scale: "SCALE",
                units: "UNITS",
                number: "DRAWING NUMBER",
                company: "COMPANY",
            },
            // A sheet's size is its Format, and a scale in capitals has SS for ß.
            Language::German => Words {
                section: "SCHNITT",
                detail: "EINZELHEIT",
                view: "ANSICHT",
                flat: "ABWICKLUNG",
                up: "HOCH",
                down: "RUNTER",
                drawn_by: "GEZEICHNET",
                date: "DATUM",
                sheet: "FORMAT",
                revision: "REVISION",
                part: "TEIL",
                material: "WERKSTOFF",
                scale: "MASSSTAB",
                units: "EINHEIT",
                number: "ZEICHNUNGSNUMMER",
                company: "FIRMA",
            },
        }
    }
}
