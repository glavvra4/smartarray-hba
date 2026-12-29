//! Why a command fails.

use std::path::{Path, PathBuf};
use std::{fmt, io};

use pm8011_image::Bank;

/// A failure of a command. The cause is part of the text, so [`std::error::Error::source`] does not repeat it.
#[derive(Debug)]
pub(crate) enum ToolError {
    /// The file cannot be read.
    Read { path: PathBuf, source: io::Error },
    /// The file or directory cannot be created or written; most often the file already exists.
    Write { path: PathBuf, source: io::Error },
    /// The standard output is closed.
    Output(io::Error),
    /// The file is not a valid flash image.
    Image { path: PathBuf, source: pm8011_image::Error },
    /// The bank of the dump has no image to take or to compare.
    Bank { path: PathBuf, bank: Bank, source: pm8011_image::Error },
    /// The component cannot be packed or unpacked.
    Component { name: String, source: pm8011_image::Error },
    /// The file cannot be the boot block of an image.
    Bootblock { path: PathBuf, source: pm8011_image::Error },
    /// The ILA would not load the file.
    Elf { path: PathBuf, source: pm8011_image::Error },
    /// The Option ROM or EFI input file is invalid.
    OptionRom { path: PathBuf, source: pm8011_image::Error },
    /// The packed component does not unpack to the input: an error of the packer.
    RoundTrip { name: String },
    /// The report of the checks has failures.
    ChecksFailed { count: usize },
}

impl ToolError {
    pub(crate) fn write(path: &Path, source: io::Error) -> Self {
        Self::Write { path: path.to_owned(), source }
    }
}

impl fmt::Display for ToolError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Read { path, source } => write!(f, "failed to read {path:?}: {source}"),
            Self::Write { path, source } => write!(f, "failed to write {path:?}: {source}"),
            Self::Output(source) => write!(f, "failed to write output: {source}"),
            Self::Image { path, source } => write!(f, "{path:?} is not a PM8011 firmware image: {source}"),
            Self::Bank { path, bank, source } => {
                let number = match bank {
                    Bank::First => 1,
                    Bank::Second => 2,
                };
                write!(f, "{path:?}, bank {number}: {source}")
            }
            Self::Component { name, source } => write!(f, "{name}: {source}"),
            Self::Bootblock { path, source } => write!(f, "{path:?}: {source}"),
            Self::Elf { path, source } => write!(f, "{path:?} cannot be loaded by ILA: {source}"),
            Self::OptionRom { path, source } => write!(f, "{path:?}: {source}"),
            Self::RoundTrip { name } => write!(f, "{name}: packed container does not decompress back to original data"),
            Self::ChecksFailed { count } => write!(f, "checks failed: {count}"),
        }
    }
}

impl std::error::Error for ToolError {}
