//! WebAssembly bindings of [`connector_routing`], published as the npm package
//! `@sunsided/connector-routing`.
//!
//! Values cross the border as JSON: [`input`] and [`options`] check what JavaScript passes,
//! [`output`] builds what it gets. The functions in [`drawing`], [`orthogonal`],
//! [`any_angle`] and [`tools`] connect them. Their TypeScript declarations are written by
//! hand in `index.d.ts`.
//!
//! JavaScript sees points and rectangles, never graph vertices: a route given as points is
//! looked up in the visibility graph of its scene again.
//!
//! A panic would leave the module in an undefined state, so every precondition of
//! [`connector_routing`] is checked first and reported as a JavaScript `Error`.

pub mod any_angle;
pub mod bridge;
pub mod drawing;
pub mod input;
pub mod options;
pub mod orthogonal;
pub mod output;
pub mod tools;
