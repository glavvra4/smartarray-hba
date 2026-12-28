//! Where the optional stock 6.64 image of HPE is. It is proprietary and stays out of the repository.

use std::path::PathBuf;
use std::{env, fs};

/// The environment variable with the path of the stock firmware image.
const VARIABLE: &str = "PM8011_STOCK_FW";

/// Returns the path named by `PM8011_STOCK_FW`, or `None` when the variable is unset or empty.
///
/// A named file that cannot be read is an error of whoever has named it: the test fails.
pub(crate) fn path() -> Option<PathBuf> {
    let path = PathBuf::from(env::var_os(VARIABLE).filter(|value| !value.is_empty())?);
    assert!(fs::File::open(&path).is_ok(), "{VARIABLE}: {path:?} cannot be read");
    Some(path)
}
