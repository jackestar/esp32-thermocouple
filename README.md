<h3 align="center">ESP32-S2 Based Thermocouple Dirver</h3>

<div align="center">
<img alt="icon" src="./icon.png" width="96">

K type Thermocouple Driver with an ESP32S2 and AD620AN

</div>
<div align="center">
<img alt="PCB" src="./src/PCB.png" width="250">
<img alt="Render" src="./src/render.png" width="250">
</div>

### Materials

* ESP32-S2
* LM356
* AD620AN
* ~~LM35~~
* [TC33X-2-103E](https://componentsearchengine.com/part-view/TC33X-2-103E/Bourns) (or equivalent footprint)
* HD44780 compatible display (M220)

### Proyect Structure

**IDF code**
FLAGS: 
 * TEST (breadboard/PCB)
 * DEBUG (SERIAL OUTPUT)

**Kicad**

> The last version is made for a 1-wire temperature module, the PCB can include LM35/LM335 like the example in [Commit 6ab5541](https://github.com/jackestar/esp32-thermocouple/commit/6ab55410f83fd76fe158129e17a911ef169d20fd)

[Schematics](https://drive.google.com/file/d/1VI-K4AP-6Zn-riyoL27dazs5YGQ4XYhY/view)
