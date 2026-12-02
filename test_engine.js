// Run with: node tests/test_engine.js   (no dependencies)
const E = require('../engine.js');
const res = E.runSelfChecks();
res.forEach((r) => console.log((r.pass ? 'PASS ' : 'FAIL ') + r.name + '\n     ' + r.detail));
const ok = res.filter((r) => r.pass).length;
console.log('\n' + ok + ' / ' + res.length + ' checks passed');
process.exit(ok === res.length ? 0 : 1);
