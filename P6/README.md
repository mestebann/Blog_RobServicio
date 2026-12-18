# Blog_RobServicio

El objetivo es que el coche recorra el circuito conducido por una red neuronal que, a partir de la imagen de la cámara, decide directamente la velocidad lineal (v) y la angular (w). Es un control de extremo a extremo (end to end): no se programa cómo seguir la línea, sino que la red aprende a conducir imitando a un piloto experto, a partir de un dataset de imágenes etiquetadas con sus comandos. La red se entrena en el ordenador con PyTorch y se exporta a ONNX, que es el formato que carga el ejercicio.

Para ello he grabado un dataset propio de 16 092 imágenes en Montreal, Montmeló y Nürburgring, en sentido horario y antihorario. El circuito simple se ha reservado para la prueba final, así que la red no lo ha visto nunca.

Antes, entrené la misma red con el dataset combinado de la guía. Tiene 50 000 imágenes, pero solo 16 543 distintas, y de curva fuerte apenas unas 220 hacia cada lado, repetidas unas 45 veces cada una. Con él, la red completaba el simple en 98 s y también Montreal, pero se salía en las curvas cerradas de Montmeló y Nürburgring, justo donde menos ejemplos tiene. Por eso la versión final usa el dataset propio, que tiene unas seis veces más imágenes de curva fuerte.

La práctica la he dividido en cuatro pasos: grabar el dataset, prepararlo, entrenar la red y exportarla a ONNX para conducir con ella.

## PASO 1: GRABACIÓN DEL DATASET

Como piloto experto se usa un sigue-líneas: un PID sobre el centroide de la línea roja, con la v entre 1,5 y 10,5 m/s y la w hasta ±4,2 rad/s. `grabar_dataset.py` es ese código con la grabación añadida, y se ejecuta en el propio ejercicio. Para que las imágenes queden en el ordenador, el contenedor de Docker se lanza con la carpeta montada (`-v ~/SERVICIOS/Practicas/P6/mi_dataset:/mi_dataset`).

El grabador funciona así:

- La cámara manda 20 imágenes por segundo y el bucle va a 30 Hz, así que cada imagen se guarda con la media de los comandos que se mandaron mientras era la última, que es lo que se aplicó de verdad.
- En recta se guarda una de cada dos imágenes, y en curva (|w| > 0,3 rad/s), todas. Las imágenes en las que el piloto ha perdido la línea no se guardan.
- Cada imagen tiene su fila en `label.csv`, con su v, su w, el circuito, el sentido y la sesión, que es la fecha y hora de la grabación.

Para el sentido antihorario no hace falta tocar el código: antes de darle al play, se gira el coche 180º en Gazebo con la herramienta de rotación.

En cada circuito y sentido se graba también una vuelta con perturbaciones, para que la red aprenda a volver a la línea: cada 3-5 s se suma a la w que se manda al coche un giro extra de 0,4-0,8 rad/s durante 0,3-0,6 s, y en el CSV se guarda la w del piloto, que es la que corrige el desvío. El coche nunca llegó a perder la línea, y no hace falta: lo importante es que la red vea el coche desviado y la corrección.

En total son 12 vueltas y 16 092 imágenes: 7728 de vueltas normales y 8364 de vueltas con perturbaciones. Por circuito, en sentido horario y antihorario, Montreal tiene 3726 y 3783, Montmeló 2576 y 2358, y Nürburgring 1826 y 1823.

### Problemas y soluciones

- El coche oscilaba mucho al grabar: la primera versión guardaba cada imagen en PNG dentro del bucle de control, y cada escritura retrasaba el comando. El derivativo, que es lo que frena las oscilaciones, solo actúa en la primera iteración de cada imagen nueva. Como esa iteración se alargaba, enseguida llegaba otra sin derivativo, y la vuelta a Montreal tardó 229 s haciendo eses. Ahora las imágenes las escribe en JPG un hilo aparte y el coche conduce igual que sin grabar: la vuelta bajó a 186 s. La vuelta con eses se borró, porque habría enseñado a la red a oscilar.

## PASO 2: PREPARACIÓN DEL DATASET

`preparar_mi_dataset.py` recorta cada imagen desde la fila 240, para quitar el cielo, y la reduce a 200 x 66 píxeles, que es la entrada de la red. Para ver el reparto, divide w en cinco categorías: recta (|w| ≤ 0,1 rad/s), curva (hasta 1 rad/s) y curva fuerte, hacia cada lado. Hay 4647 imágenes de recta, 4512 y 4187 de curva y 1423 y 1323 de curva fuerte.

<img width="1400" height="900" alt="histogramas" src="https://github.com/user-attachments/assets/77d97dfc-16b7-48d6-b0f8-d86eb01ee677" />

La validación se separa por tramos: cada grabación se parte en tramos de 100 imágenes seguidas y el 20 % de los tramos va a validación. Quedan 12 802 imágenes para entrenar y 3290 para validar.

## PASO 3: RED PILOTNET Y ENTRENAMIENTO

La red es PilotNet, la que propuso NVIDIA para conducir con una cámara: cinco capas convolucionales y cuatro totalmente conectadas, con 252 230 parámetros. Respecto a la original, tiene dos salidas (v y w) en vez de una y un dropout del 20 %.

`entrenar.py` la entrena en la CPU y el error cuadrático medio de v y w. Cada época son 15 000 imágenes sacadas al azar con pesos, para que las cinco categorías salgan igual de a menudo. En cada lote, la mitad de las imágenes se ponen en espejo, cambiando el signo de w, y a todas se les cambia el brillo al azar. La pérdida de validación es la media de la de cada categoría, y se guarda el modelo de la mejor época. Si no mejora en 3 épocas, la tasa de aprendizaje se divide entre 2, y si no mejora en 8, el entrenamiento se para.

La mejor época fue la primera. En validación, el error medio de w es de 0,10 rad/s (R² = 0,96): 0,05 en recta, 0,09-0,12 en curva y 0,14-0,16 en curva fuerte. El de v es de 0,12 m/s (R² = 0,99).

<img width="800" height="500" alt="curvas_perdida" src="https://github.com/user-attachments/assets/5fab84f6-1a82-413f-9f30-b4e88ae2c42b" />

### Problemas y soluciones

- Las curvas fuertes son las que menos hay: hay más de tres veces más imágenes de recta que de curva fuerte hacia cada lado, y con un muestreo normal la red aprendería sobre todo a ir recto. Por eso cada época se saca con pesos y la pérdida de validación hace la media por categorías, así que las curvas fuertes cuentan lo mismo que las rectas. El espejo también ayuda, porque cada curva a la derecha sirve como curva a la izquierda.

- El mejor modelo era el de la primera época: después, la pérdida de validación subía y bajaba mucho, seguramente por unas pocas curvas muy cerradas, con w cerca de ±4 rad/s, en las que la red se queda corta. Como las métricas eran buenas, se probó en el simulador antes de tocar el entrenamiento, y es el modelo final.

## PASO 4: EXPORTACIÓN A ONNX Y CONDUCCIÓN

`exportar_onnx.py` exporta el modelo a un único fichero `modelo_propio.onnx` de 1 MB, con una entrada fija de 1 x 3 x 66 x 200, y comprueba con 300 imágenes de validación que da lo mismo que PyTorch: la diferencia es menor de una millonésima, y el modelo tarda 0,66 ms por imagen.

En el ejercicio, `conducir_red.py` carga el modelo con `model_path_func` y onnxruntime. En cada iteración hace a la imagen de la cámara el mismo recorte y la misma reducción que en el entrenamiento, se la pasa a la red y manda al coche la v y la w que devuelve. El bucle va a 30 Hz, el ritmo que tenía el piloto al grabar.

A toda velocidad completa el simple en 71 s en los dos sentidos.

### Problemas y soluciones

- A toda velocidad oscilaba y se chocaba: la red ha aprendido a ir como el sigue-líneas experto, a hasta 10,5 m/s. Decide con una sola imagen, sin un derivativo que frene las oscilaciones, y a 10 m/s el coche avanza medio metro entre dos imágenes, así que un pequeño error en w crece antes de corregirse. En el simple, con curvas amplias, le da tiempo a recuperarse; en las horquillas y chicanes de los otros circuitos, no. Multiplicar v y w por 0,7 no cambia el radio de giro (v/w), así que el coche sigue la misma trayectoria, pero más despacio y con más imágenes por metro. Con el factor deja de oscilar y completa todos los circuitos.

## PRUEBAS

La prueba se hace en el circuito simple, que la red no ha visto al entrenar. Con la versión final (`modelo_propio.onnx` y FACTOR_VELOCIDAD = 0.7), el coche completa la vuelta sin salirse y sin hacer eses en los dos sentidos: 95 s en sentido horario y 96 s en antihorario. Los tiempos son del cronómetro de la aplicación, que cuenta tiempo real, así que dependen de lo rápido que vaya Gazebo en el ordenador.

## DATASET PROPIO

El dataset está subido como release de este repositorio: [mi_dataset.zip](https://github.com/mestebann/Blog_RobServicio/releases/download/v1.0.0/mi_dataset.zip)

Dentro está la carpeta `images`, con las 16 092 imágenes en JPG de 640 x 480, y `label.csv`, con las columnas `image`, `v`, `w`, `circuito`, `sentido` y `sesion`. Las sesiones que acaban en `_pert` son las vueltas con perturbaciones.

## VÍDEOS

### Circuito simple, sentido horario

[Grabación de pantalla desde 2026-12-15 11-54-51.webm](https://github.com/user-attachments/assets/ca455f4e-ff88-45a0-836f-e31b882fd7be)

### Circuito simple, sentido antihorario

[Grabación de pantalla desde 2026-12-15 11-57-14.webm](https://github.com/user-attachments/assets/403072b5-ae13-4cc8-9c06-b9c29e416fea)








































