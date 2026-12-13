// Writes target/golden.ts from target/golden.json: every case as a typed call and a typed
// result, so that `tsc` fails when index.d.ts does not describe what the functions take and
// return.
import { readFileSync, writeFileSync } from "node:fs";

const target = new URL("../target/", import.meta.url);
const cases = JSON.parse(readFileSync(new URL("golden.json", target)));

const lines = cases.map(
  ({ name, arguments: args, expected }) =>
    `{ const result: ReturnType<typeof routing.${name}> = ${JSON.stringify(expected)}; void result; ` +
    `routing.${name}(${args.map((arg) => JSON.stringify(arg)).join(", ")}); }`,
);

writeFileSync(
  new URL("golden.ts", target),
  `import * as routing from "@sunsided/connector-routing";\n${lines.join("\n")}\n`,
);
