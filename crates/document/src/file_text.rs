//! The text of a file a feature keeps in full, such as an imported STEP file's.

use std::fmt;
use std::ops::Deref;
use std::sync::{Arc, OnceLock};

/// The text of a file a feature keeps in full, such as an imported STEP file's. A copy of the feature shares it rather than
/// copying it, and it's read through once for the hash a rebuild's key takes of it, and once more for its SHA-256 if
/// that's asked for, however often each is asked for after. It's never changed in place: a new text is a new `FileText`.
#[derive(Clone, Default)]
pub struct FileText(Arc<Inner>);

#[derive(Default)]
struct Inner {
    text: String,
    hash: OnceLock<u64>,
    sha256: OnceLock<String>,
}

impl FileText {
    pub fn new(text: String) -> FileText {
        FileText(Arc::new(Inner { text, ..Inner::default() }))
    }

    pub fn as_str(&self) -> &str {
        &self.0.text
    }

    /// A 64-bit hash of the text, for a rebuild's key.
    pub fn hash(&self) -> u64 {
        *self.0.hash.get_or_init(|| {
            let mut h = 0xcbf29ce484222325u64;
            for b in self.0.text.as_bytes() {
                h = (h ^ *b as u64).wrapping_mul(0x100000001b3);
            }
            h ^ (h >> 29)
        })
    }

    /// The text's SHA-256, as 64 lower-case hex digits, the name an app can keep it under apart from the document.
    pub fn sha256(&self) -> &str {
        self.0.sha256.get_or_init(|| crate::sha256::hex(self.0.text.as_bytes()))
    }

    #[cfg(test)]
    pub(crate) fn knows_sha256(&self) -> bool {
        self.0.sha256.get().is_some()
    }

    /// Whether the two are one text, shared, rather than equal texts.
    pub fn same(&self, other: &FileText) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Deref for FileText {
    type Target = str;
    fn deref(&self) -> &str {
        &self.0.text
    }
}

impl From<String> for FileText {
    fn from(text: String) -> FileText {
        FileText::new(text)
    }
}

impl From<&str> for FileText {
    fn from(text: &str) -> FileText {
        FileText::new(text.to_string())
    }
}

impl PartialEq for FileText {
    fn eq(&self, other: &FileText) -> bool {
        self.same(other) || self.0.text == other.0.text
    }
}

/// Its size and hash, not the text: this is what a rebuild's key is made from, and a file can be a hundred megabytes.
impl fmt::Debug for FileText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "FileText({} bytes, {:016x})", self.0.text.len(), self.hash())
    }
}
