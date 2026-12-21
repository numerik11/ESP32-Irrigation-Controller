import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { gunzipSync } from 'node:zlib';
import { createHash } from 'node:crypto';
import test from 'node:test';

const read = async path => (await readFile(new URL('../' + path, import.meta.url), 'utf8')).replaceAll('\r\n', '\n');
const header = await read('firmware/ESP32-Irrigation/ui_styles.h');
const common = await read('web/shared.css');
for (const name of ['home', 'setup', 'diagnostics', 'events']) {
  test(name + ' embeds current CSS with a content-specific cache URL', async () => {
    const css = await read('web/' + name + '.css') + common;
    const digest = createHash('sha256').update(css).digest('hex').slice(0, 12);
    assert.ok(header.includes('/ui-' + name + '-' + digest + '.css'), 'Run python web/build_styles.py');
    const bytes = header.split(name + 'Css[] PROGMEM = {')[1].split('};')[0].match(/\d+/g);
    assert.equal(gunzipSync(Buffer.from(bytes.map(Number))).toString(), css);
  });
}
