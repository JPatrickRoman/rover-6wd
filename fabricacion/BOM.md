# Lista de materiales: rover_6wd

Masa total estimada: **4.63 kg** (piezas impresas + componentes; sin cables ni tornillería, ~0.1 kg más). Filamento: **2.72 kg**. Cama supuesta: 220x220x250 mm.

## Piezas impresas (`stl/`, ya orientadas para imprimir)

| Pieza | Cant. | Material | Relleno | g/u | Tamaño (mm) | Cabe | Nota |
|---|---|---|---|---|---|---|---|
| bandeja | 1 | PETG | 30 % | 322 | 210x156x80 | sí |  |
| tapa | 1 | PETG | 100 % | 111 | 210x150x20 | sí |  |
| barra_diferencial | 1 | PETG | 30 % | 16 | 18x180x8 | sí |  |
| mastil | 1 | PETG | 30 % | 20 | 26x26x110 | sí |  |
| cabeza_camara | 1 | PETG | 30 % | 28 | 30x60x36 | sí |  |
| buje_balancin_izq | 1 | PETG | 50 % | 103 | 178x162x47 | sí | relleno 50 %: lleva el peso del rover |
| nodo_delantero_izq | 1 | PETG | 30 % | 56 | 41x85x72 | sí |  |
| buje_bogie | 2 | PETG | 30 % | 26 | 40x27x54 | sí |  |
| nodo_central_izq | 1 | PETG | 30 % | 35 | 30x82x44 | sí |  |
| horquilla_izq | 3 | PETG | 30 % | 50 | 54x94x91 | sí |  |
| carcasa_motor | 6 | PETG | 30 % | 42 | 55x55x81 | sí | la misma para los dos lados (girada 180°) |
| nodo_trasero_izq | 1 | PETG | 30 % | 37 | 50x85x40 | sí |  |
| neumatico | 6 | TPU | 100 % | 90 | 111x112x60 | sí | TPU 95A, 100 %; se mete a presión sobre la llanta |
| llanta | 6 | PETG | 30 % | 102 | 100x100x64 | sí |  |
| buje_balancin_der | 1 | PETG | 50 % | 103 | 178x162x47 | sí | relleno 50 %: lleva el peso del rover |
| nodo_delantero_der | 1 | PETG | 30 % | 56 | 41x85x72 | sí |  |
| nodo_central_der | 1 | PETG | 30 % | 35 | 30x82x44 | sí |  |
| horquilla_der | 3 | PETG | 30 % | 50 | 54x94x91 | sí |  |
| nodo_trasero_der | 1 | PETG | 30 % | 37 | 50x85x40 | sí |  |

## Componentes

| Componente | Cant. | Nota |
|---|---|---|
| Motorreductor JGB37-520 12V 35rpm con encoder (eje de 6 mm en D, excéntrico 7 mm) | 6 | 0.6 N·m nominal, 1.8 N·m de bloqueo (tabla del vendedor: comprobar) |
| Servo DS3235SG 35 kg·cm (40x20x40.5, eje 25T) + bocina metálica redonda 25T | 4 | dirección de las esquinas, 3.4 N·m |
| Rodamiento 608ZZ (8x22x7) | 8 | 2 por buje: balancines y bogies |
| Acople de brida para eje de 6 mm (brida ⌀22, 4 x M3 a ⌀16) | 6 | une el eje del motor con la llanta |
| Raspberry Pi 4 (4 GB) + microSD | 1 | ROS 2; separadores M2.5 en la bandeja |
| Driver de motores doble Cytron MDD10A (o similar ≥ 5 A por canal) | 3 | el JGB37 pide 3–5 A al bloquearse: L298N/TB6612 se quedan cortos |
| Controlador de servos PCA9685 | 1 | para los 4 servos de dirección |
| Regulador 5 V 3 A (Raspberry Pi) y 6.8 V 8 A (servos) | 2 |  |
| Batería LiPo 3S 2200 mAh (106x34x25, XT60) | 1 | en la bandeja con dos correas de 20 mm |
| IMU BNO055 | 1 |  |
| Cámara Raspberry Pi Module 3 + cable de 50 cm | 1 | en la cabeza del mástil |
| Varilla roscada M3 x 120 + 4 rótulas M3 | 2 | barra del diferencial ↔ palancas de los bujes |
| Tubo cuadrado de aluminio 20x20x1.5 | 1 | cortar: 2 x 168 mm (balancín, tramo delantero) y 2 x 230 mm (bogie); total 0.80 m |

## Tornillería

| Elemento | Cant. |
|---|---|
| Tornillo M8x45 + tuerca autoblocante + 2 arandelas (ejes de balancines y bogies) | 4 |
| Tornillo M4x30 + tuerca (zócalos de tubo: 2 por zócalo, 12 zócalos) | 24 |
| Tornillo M3x6 (cara del motor: 6 por motor) | 36 |
| Tornillo M3x10 + inserto M3 (brida del tubo del motor: 3 por rueda) | 18 |
| Tornillo M3x8 (llanta ↔ acople: 4 por rueda) | 24 |
| Tornillo M3x8 (bocinas de dirección: 4 por servo; nodos centrales: 4 a insertos) | 24 |
| Tornillo M3x10 + inserto M3 (orejas de los servos: 4 por servo) | 16 |
| Tornillo M3x16 + inserto M3 (tapa) | 4 |
| Tornillo M2.5x6 (Raspberry Pi) y M2x6 (cámara) | 8 |

## Notas de impresión y montaje

- PETG: 4 perímetros, 30 % de relleno; nodos y bujes al 50 % (aguantan el peso en los tornillos M4). Neumáticos en TPU 95A al 100 %.
- Rodamientos 608: a presión en los bujes (holgura 0.05 mm por radio); si entran flojos, una gota de fijador de rodamientos.
- Zócalos de tubo: taladra los tubos de aluminio con los nodos como plantilla (⌀4.5) y fíjalos con M4.
- Dirección: centra los servos (1500 µs) con las ruedas rectas ANTES de atornillar las horquillas.
- El eje del JGB37 está 7 mm por debajo del centro del motor: la carcasa ya lo tiene en cuenta; monta el motor con el eje hacia abajo.
- Diferencial: barra sobre la tapa unida a las palancas de los dos bujes con varillas M3 y rótulas; ajusta su largo con el rover en llano para que el cuerpo quede horizontal.
