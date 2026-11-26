// Faithful viewport rendering of the generated native SVG, never a KiCad source edit.
const fs = require('fs');
const path = require('path');
const sharp = require('C:/Users/Kartik/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/sharp');
let svg = fs.readFileSync(path.join(__dirname, process.argv[2] || 'custom-pad-copy-parked-paste.svg'), 'utf8');
const old = 'width="419.9890mm" height="297.0022mm" viewBox="0.0000 0.0000 419.9890 297.0022"';
if (!svg.includes(old)) throw new Error('Unexpected native SVG viewport');
svg = svg.replace(old, 'width="800px" height="1000px" viewBox="386 50 8 10"');
sharp(Buffer.from(svg)).flatten({background: '#fff'}).png()
  .toFile(path.join(__dirname, process.argv[3] || 'mod3-native-paste-reopened.png'))
  .then(info => console.log(JSON.stringify(info)));
