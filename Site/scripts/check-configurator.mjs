import assert from "node:assert/strict";
import { readFile, stat } from "node:fs/promises";

for (const route of ["index.html", "ja/index.html"]) {
  const html = await readFile(`dist/${route}`, "utf8");
  assert.doesNotMatch(html, /configurator\.jumbleq\.io/);
  assert.equal(html.match(/href="\/configurator\/"/g)?.length, 3, route);
}

const app = await readFile("dist/configurator/index.html", "utf8");
const assets = new Set(["/configurator/og.png", "/configurator/favicon.svg"]);
for (const [, path] of app.matchAll(/(?:src|href)="(\/[^"]+)"/g)) {
  assert.ok(path.startsWith("/configurator/"), `Unexpected asset URL: ${path}`);
  assets.add(path.split(/[?#]/)[0]);
}

for (const ext of [".css", ".js", ".woff2"]) {
  assert.ok([...assets].some(path => path.endsWith(ext)), `Missing ${ext} assets`);
}
for (const path of assets) {
  const file = await stat(`dist${path}`);
  assert.ok(file.isFile() && file.size > 0, path);
}

console.log(`Verified both product pages and ${assets.size} Configurator assets.`);
