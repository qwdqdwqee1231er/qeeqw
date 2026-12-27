# PARADOX: 45 секунд

Готовая игра: `index.html`. Один файл, интернет не нужен. Откройте его двойным щелчком в Chrome, Edge или Firefox. На телефоне перешлите файл себе и откройте в Chrome.

| Клавиши | Действие |
|---|---|
| W A S D, стрелки | ехать |
| Пробел | ручной тормоз |
| Q | перемотка назад, удерживать |
| E | записать копию и начать следующую попытку |
| R | попытка заново |
| X | убрать последнюю копию |
| C, L, Esc | камера, фары, пауза |

Шкалу времени сверху можно тянуть мышью или пальцем.

## Сборка и проверка

    npm install
    npm run build          # собирает index.html из src/
    npm run model          # выгружает models/vector.blend в игру, нужны Blender 4.0 и numpy
    npm test               # физика, уровни, перемотка, трафик (Node)
    npm run test:browser   # сценарии в Chromium, нужен Playwright

`models/vector.blend` машина «Вектор» (кузов и колёса сделаны в Blender), `soft/softbody.cpp` мягкое тело из узлов и балок на C++, `vehicles/*.jbeam` узлы и балки машин, `src/sim.js` физика и время, `src/city.js` город и маршруты, `src/levels.js` уровни, `src/render/` графика, `src/ui.js` интерфейс.

Использованы three.js (MIT) и шрифты Sofia Sans (SIL OFL 1.1).
