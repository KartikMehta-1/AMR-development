// Real stdio MCP client for an isolated schematic pilot, not backend API calls.
import {Client} from 'file:///C:/Users/Kartik/.codex/tools/kicad-mcp/node_modules/@modelcontextprotocol/sdk/dist/esm/client/index.js';
import {StdioClientTransport} from 'file:///C:/Users/Kartik/.codex/tools/kicad-mcp/node_modules/@modelcontextprotocol/sdk/dist/esm/client/stdio.js';
import {writeFile, readFile} from 'node:fs/promises';
import {createWriteStream} from 'node:fs';
import {createHash} from 'node:crypto';
import {dirname, join} from 'node:path';
import {fileURLToPath} from 'node:url';

const output = dirname(fileURLToPath(import.meta.url));
const install = 'C:/Users/Kartik/.codex/tools/kicad-mcp';
const mode = process.argv[2] ?? 'inspect';
if (!['inspect', 'repair', 'targeted', 'verify'].includes(mode)) throw Error('Unknown mode');
const sheet = join(output, 'project/06_regulators_logic.kicad_sch');
const root = join(output, 'project/AMR_Power_Safety_A.kicad_sch');
const client = new Client({name: 'amr-isolated-schematic-pilot', version: '1.0.0'});
const transport = new StdioClientTransport({
  command: 'C:/Program Files/nodejs/node.exe',
  args: [join(install, 'dist/index.js')],
  cwd: install,
  env: {...process.env, KICAD_PYTHON: join(install, '.venv/Scripts/python.exe'),
    PYTHONNOUSERSITE: '1', KICAD_MCP_LOG_LEVEL: 'error',
    KICAD_INTERACTIVE_SCHEMATIC: '0', KICAD_GUI_DRIVER_ENABLE: '0'},
  stderr: 'pipe',
});
const log = createWriteStream(join(output, `mcp-${mode}-stderr.log`));
transport.stderr?.pipe(log);
let readyTimer;
const ready = new Promise((resolve, reject) => {
  readyTimer = setTimeout(() => reject(Error('KiCad MCP backend did not become ready')), 180000);
  transport.stderr?.on('data', chunk => {
    if (chunk.toString().includes('KiCAD MCP SERVER READY')) {
      clearTimeout(readyTimer);
      resolve();
    }
  });
});
const calls = [];
async function call(name, args, imageName) {
  const result = await client.callTool({name, arguments: args}, undefined, {timeout: 180000});
  const record = {name, arguments: args, isError: result.isError ?? false, content: []};
  for (const block of result.content ?? []) {
    if (block.type === 'image') {
      const imagePath = join(output, `${imageName ?? name}.png`);
      await writeFile(imagePath, Buffer.from(block.data, 'base64'));
      record.content.push({type: 'image', path: imagePath, mimeType: block.mimeType});
      console.log(`${name}: image saved to ${imagePath}`);
    } else {
      record.content.push(block);
      if (block.type === 'text') console.log(`${name}: ${block.text}`);
    }
  }
  calls.push(record);
  await writeFile(join(output, `mcp-${mode}-calls.json`), JSON.stringify(calls, null, 2));
  if (result.isError || record.content.some(b => b.type === 'text' && /^Failed|^ERC failed/i.test(b.text))) {
    throw Error(`MCP tool failed: ${name}`);
  }
  return result;
}
const digest = async () => createHash('sha256').update(await readFile(sheet)).digest('hex');
try {
  await client.connect(transport, {timeout: 180000});
  console.log('MCP initialize successful:', client.getServerVersion());
  const inventory = await client.listTools();
  await writeFile(join(output, 'tool-inventory.json'), JSON.stringify(inventory, null, 2));
  console.log(`tools/list: ${inventory.tools.length} tools`);
  console.log('Waiting for the KiCad backend ready signal');
  await ready;
  if (mode === 'inspect') {
    const before = await digest();
    await call('get_schematic_component', {schematicPath: sheet, reference: 'Q6'});
    await call('get_schematic_component', {schematicPath: sheet, reference: 'R42'});
    await call('lint_schematic_cosmetic', {schematicPath: sheet, passes: ['orient_labels'], dryRun: true});
    await call('suggest_schematic_declutter', {schematicPath: sheet, apply: false});
    await call('get_schematic_view_region', {schematicPath: sheet, x1: 192, y1: 110, x2: 267, y2: 159, width: 1500, height: 980}, 'before-usb-control');
    if (before !== await digest()) throw Error('Read-only inspection modified the sheet');
    console.log('PASS: read/dry-run calls left the sheet unchanged');
  } else if (mode === 'repair') {
    // Only pin-facing label text; no hide-pin-name pass and no symbol/wire moves.
    await call('lint_schematic_cosmetic', {schematicPath: sheet, passes: ['orient_labels'], dryRun: false});
    await call('get_schematic_view_region', {schematicPath: sheet, x1: 192, y1: 110, x2: 267, y2: 159, width: 1500, height: 980}, 'after-usb-control');
    await call('get_schematic_view', {schematicPath: sheet, width: 3200, height: 2263}, 'after-sheet06');
  } else if (mode === 'targeted') {
    // Replace exactly three cosmetic labels at their existing electrical anchors.
    // Deletion/addition regenerates their UUIDs; full graph comparison is required.
    for (const label of [
      {netName: 'PACK_NEG', x: 215.9, y: 123.19, orientation: 270},
      {netName: 'PACK_NEG', x: 204.47, y: 121.92, orientation: 270},
      {netName: 'USB_HUB_EN_UVLO', x: 232.41, y: 144.78, orientation: 270},
    ]) {
      await call('delete_schematic_net_label', {schematicPath: sheet, netName: label.netName, position: {x: label.x, y: label.y}});
      await call('add_schematic_net_label', {schematicPath: sheet, netName: label.netName, position: [label.x, label.y], orientation: label.orientation, labelType: 'label'});
    }
    await call('get_schematic_view_region', {schematicPath: sheet, x1: 185, y1: 110, x2: 267, y2: 175, width: 1640, height: 1300}, 'targeted-usb-control');
    await call('get_schematic_view', {schematicPath: sheet, width: 3200, height: 2263}, 'targeted-sheet06');
  } else {
    await call('run_erc', {schematicPath: root});
    await call('export_schematic_pdf', {schematicPath: root, outputPath: join(output, 'after.pdf')});
  }
} finally {
  clearTimeout(readyTimer);
  await client.close();
  log.end();
}
