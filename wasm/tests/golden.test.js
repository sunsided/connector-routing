// Every function must return exactly what the Rust crate returns natively.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";
import * as routing from "@sunsided/connector-routing";

const cases = JSON.parse(readFileSync(new URL("../target/golden.json", import.meta.url)));

for (const [index, { name, arguments: args, expected }] of cases.entries()) {
  test(`${index}: ${name}`, () => {
    assert.deepEqual(routing[name](...args), expected);
  });
}

test("the drawings are worth something", () => {
  const drawings = cases.filter(({ name }) => name === "draw");
  assert.ok(drawings.length > 1);
  for (const { arguments: [, edges], expected } of drawings) {
    assert.equal(expected.routes.length, edges.length);
    for (const route of expected.routes) {
      assert.equal(routing.checkOrthogonal(route, expected.boxes), undefined);
    }
  }
  assert.ok(drawings.some(({ expected }) => expected.full));
  assert.ok(drawings.some(({ expected }) => expected.graph === "channels"));
});
