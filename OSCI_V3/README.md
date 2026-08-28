# Pico 2 W + AD7606 a 10 kS/s

Adquisicion simultanea de los ocho canales de un AD7606 clasico mediante la
interfaz serie, con salida binaria por USB para procesarla en Python.

## Cableado

| AD7606 | Pico 2 W |
|---|---:|
| RANGE | GP12 |
| CONVST A y B unidos | GP13 |
| RESET | GP14 |
| BUSY | GP15 |
| DOUTA | GP16 |
| CS | GP17 |
| RD/SCLK | GP18 |
| Encoder A | GP6 |
| Encoder B | GP7 |
| HX711 SCK | GP2 |
| HX711 DT/DOUT | GP9 |

GP19 no se utiliza con el AD7606 clasico. `PAR/SER/BYTE SEL` debe estar a nivel
alto, `OS0..OS2` a GND y `VDRIVE` a 3.3 V. Las masas de ambas placas deben estar
unidas. El AD7606 conserva su alimentacion analogica de 5 V.

## Compilar y cargar

1. Instalar la extension PlatformIO en VS Code.
2. Abrir esta carpeta y ejecutar **PlatformIO: Upload**.
3. Si la carga automatica falla, conectar la Pico manteniendo presionado BOOTSEL.

## Capturar un CSV

```powershell
py -m pip install -r requirements.txt
py tools/capture.py COM5 -n 200000 -o ad7606.csv
```

El CSV guarda los codigos ADC con signo. Para convertirlos a voltios, con el
rango de +-10 V configurado actualmente: `voltios = codigo * 10.0 / 32768.0`.
Cambiar `RANGE_10V` en `include/ad7606_config.h` para seleccionar +-5 V.

## Graficar en tiempo real

Cerrar el monitor serie y ejecutar:

```powershell
py tools/plot_live.py
```

El visualizador utiliza `COM8` de forma predeterminada, por lo que tambien se
puede abrir `tools/plot_live.py` y pulsar el boton **Run Python File** de VS Code.
Para usar otro puerto, indicarlo como argumento, por ejemplo
`py tools/plot_live.py COM5`.

La ventana muestra los ocho canales superpuestos, con colores distintos, como
en un osciloscopio, y los ultimos 10 segundos. Velocidad y carga se superponen
en un panel mecanico con ejes Y independientes, mientras el panel de señales
instantaneas ocupa la mayor parte de la ventana.
Para cambiar la ventana visible o usar el rango de +-5 V:

```powershell
py tools/plot_live.py --seconds 1 --range 5
```

La trama USB ocupa 32 bytes: `magic`, secuencia, 8 canales, contadores separados
de timeout de `BUSY` y buffer lleno, posicion del encoder y CRC-16/CCITT. A
10 kS/s genera aproximadamente 400 kB/s.

El encoder incremental se adquiere en cuadratura x4 mediante interrupciones en
GP6 y GP7. Para un encoder de 600 PPR se obtienen 2400 cuentas por vuelta. El
visualizador calcula y muestra la velocidad en RPM, en un panel sincronizado
debajo de los canales analogicos. La ventana de calculo es de 20 ms y puede
cambiarse con `--speed-window-ms`. Las entradas usan los pull-ups internos de la Pico;
las señales del encoder no deben superar 3,3 V.

El HX711 se lee de forma asincrona en GP10 (SCK) y GP9 (DT). Hasta realizar la
calibracion, el visualizador presenta cuentas relativas a la primera lectura
valida. Con el brazo de palanca de 0,50 m, despues de calibrar la fuerza se
calculara el torque como `T [N m] = F [N] * 0,50 m`.
