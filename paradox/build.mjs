// Сборка в один автономный index.html: код, стили и шрифты внутри файла
import { build } from 'esbuild'; import { readFileSync as rd, writeFileSync } from 'node:fs';
const js = (await build({ entryPoints: ['src/main.js'], bundle: true, minify: true, loader: { '.wasm': 'binary', '.car': 'binary', '.jbeam': 'text' }, format: 'iife', target: 'es2021', write: false, legalComments: 'inline' })).outputFiles[0].text.replace(/<\/script/g, '<\\/script');
const font = (n, f) => `@font-face{font-family:"${n}";src:url(data:font/woff2;base64,${rd('assets/' + f + '.woff2').toString('base64')}) format("woff2");font-weight:1 1000;font-display:block}`;
const css = (await build({ stdin: { contents: font('SofiaXC', 'sofia-xc') + font('SofiaS', 'sofia') + rd('src/style.css', 'utf8'), loader: 'css' }, minify: true, write: false })).outputFiles[0].text.replace(/@charset[^;]+;/, '');
const html = rd('src/index.html', 'utf8').replace('/*CSS*/', () => css).replace('/*JS*/', () => js); writeFileSync('index.html', html); console.log('index.html', (html.length / 1024).toFixed(0), 'КБ');
