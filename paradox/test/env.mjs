// Ядро мягкого тела и чертежи JBeam для запуска в Node
import { readFileSync as rd } from 'node:fs'; import { useSoft } from '../src/soft.js'; import { CARS } from '../src/cars.js';
const at = p => new URL('../' + p, import.meta.url); useSoft(new WebAssembly.Module(rd(at('soft/softbody.wasm'))), Object.fromEntries(CARS.map(c => [c.id, rd(at(`vehicles/${c.id}.jbeam`), 'utf8')])));
