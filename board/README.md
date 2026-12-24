# Плата v2 / Board v2

**V0.1, чертёж. Не собрана, не включена, прошивки под неё нет.** Герберов нет нарочно: сначала соберём и включим сами.

**V0.1, a drawing. Not built, never powered, no firmware.** There are no gerbers on purpose: we want to build one and power it up ourselves first.

![3D](docs/3d.png)

| узел / block | деталь / part |
|---|---|
| процессор / controller | STM32G474RET6 |
| питание и сторож / supply and watchdog | TLF35585QUS02 |
| мост мотора / motor bridge | TLE9201SG |
| ключ питания моста / bridge power switch | LM74800-Q1 |
| ток мотора / motor current | INA240 |
| CAN | TLE9251VSJ |
| разъём / connector | SICMA 24, HCCPHPE24BKA90F |

76 × 69 мм / mm, 4 слоя / layers, 182 детали / parts. KiCad 10.

## Что внутри / Files

| файл / file | |
|---|---|
| `plata-v2.kicad_pro` | проект KiCad / the KiCad project |
| [docs/schematic.pdf](docs/schematic.pdf) | схема / schematic |
| [docs/sborka.pdf](docs/sborka.pdf) | сборочный чертёж / assembly drawing |
| [docs/cheklist.md](docs/cheklist.md), [docs/proverka-2026-12-23.md](docs/proverka-2026-12-23.md) | чем и как проверяли / how it was checked (in Russian) |
| [docs/pervoe-vklyuchenie.md](docs/pervoe-vklyuchenie.md) | первое включение по шагам / first power-up, step by step (in Russian) |
| [docs/zakaz.md](docs/zakaz.md) | где лежат детали / where the parts are (in Russian) |

## Чего не хватает / What is missing

- у 54 строк перечня из 74 нет точных номеров, это мелочь: резисторы и конденсаторы / 54 of 74 BOM lines have no exact part numbers yet, all of them small resistors and capacitors
- 3D-модели разъёма: она чужая, раздавать её отдельно нельзя / the 3D model of the connector: it is not ours to give away
- посадку разъёма с живой деталью ещё не сверяли / the connector footprint has not been compared with a real part yet

## Оборот / The back

![back](docs/back.png)

Небо над барханами Хонгорын-Элс 30 июля 2027 года, 4:00, лицом на север. Барханы нарисованы ручкой газа. /
The sky over the Khongoryn Els dunes on 30 July 2027, 4:00, facing north. The dunes were drawn with the throttle grip.
