// Turns formulas into HTML: reads a JSON list of {tex, display} from standard input, writes a JSON list of strings.
globalThis.document ??= {};
const { katexModule } = await import('./katex/katex.mjs');
const katex = katexModule();
let text = '';
for await (const part of process.stdin) text += part;
const macros = { '\\ii': '\\mathrm{i}', '\\vect': '\\boldsymbol{#1}', '\\mat': '\\boldsymbol{#1}', '\\dd': '\\mathrm{d}', '\\unit': '\\,\\mathrm{#1}', '\\T': '\\mathsf{T}' };
const out = JSON.parse(text).map(({ tex, display }) => {
  try {
    return katex.renderToString(tex, { displayMode: display, output: 'html', strict: 'ignore', trust: true, throwOnError: true, macros: { ...macros } });
  } catch (e) {
    return 'ERROR ' + e.message;
  }
});
process.stdout.write(JSON.stringify(out));
