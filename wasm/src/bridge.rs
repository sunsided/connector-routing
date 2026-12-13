//! Moving values between JavaScript and Rust ([`read`], [`write`]).

use js_sys::JSON;
use serde::Serialize;
use serde::de::DeserializeOwned;
use wasm_bindgen::prelude::*;

/// Turns a panic, which is a bug in the library, into a JavaScript exception with the
/// message instead of a bare `unreachable`.
#[wasm_bindgen(start)]
fn start() {
    std::panic::set_hook(Box::new(|info| {
        wasm_bindgen::throw_str(&format!("bug in connector-routing: {info}"))
    }));
}

/// A JavaScript `Error` with the message of `error`.
#[must_use]
#[expect(
    clippy::needless_pass_by_value,
    reason = "callers hand over errors and messages, often as `map_err(error)`"
)]
pub fn error(error: impl ToString) -> JsValue {
    js_sys::Error::new(&error.to_string()).into()
}

/// Reads `value` as a `T`. `name` is the argument's name for the error message.
///
/// # Errors
///
/// Returns an `Error` if `value` is not what `T` expects.
pub fn read<T: DeserializeOwned>(name: &str, value: &JsValue) -> Result<T, JsValue> {
    // `undefined` and functions have no JSON form; `null` gives a fitting error message.
    let text = JSON::stringify(value)?.as_string();

    serde_json::from_str(text.as_deref().unwrap_or("null"))
        .map_err(|e| error(format!("invalid {name}: {e}")))
}

/// Reads an optional argument; `undefined` means the defaults.
///
/// # Errors
///
/// Returns an `Error` for an unknown option or a value that does not fit.
pub fn read_options<T: DeserializeOwned + Default>(value: &JsValue) -> Result<T, JsValue> {
    if value.is_undefined() {
        return Ok(T::default());
    }

    read("options", value)
}

/// Writes `value` as a plain JavaScript value.
///
/// # Errors
///
/// Returns an `Error` if `value` has no JSON form.
pub fn write(value: &impl Serialize) -> Result<JsValue, JsValue> {
    let text = serde_json::to_string(value).map_err(error)?;

    JSON::parse(&text)
}
