// Ядро мягкого тела и чертежи JBeam для запуска в Node
import { readFileSync as rd } from 'node:fs'; import { useSoft } from '../src/soft.js';
const at = p => new URL('../' + p, import.meta.url); useSoft(new WebAssembly.Module(rd(at('soft/softbody.wasm'))), rd(at('vehicles/car.jbeam'), 'utf8'));
