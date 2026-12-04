# Blog_RobServicio

El objetivo es que un robot aspirador sepa dónde está dentro de una casa usando solo su láser, su odometría y el plano de la casa en una imagen. Para ello se usa el algoritmo AMCL (Adaptive Monte Carlo Localization), un filtro de partículas: cada partícula es una posible pose del robot (x, y y orientación) con una probabilidad, que se actualiza comparando la lectura real del láser con la que se tendría si el robot estuviera en esa partícula. La pose real (`HAL.getPose3d()`) solo se ha usado en las pruebas, para medir errores y calibrar la odometría; el código final no la usa. La práctica la he dividido en seis pasos: los sensores y la navegación, el mapa y las partículas, el modelo de movimiento, el modelo sensorial, el remuestreo por ruleta con la estimación de la posición, y el número variable de partículas con la relocalización.

Cada vez que el robot avanza 10 cm o gira 10º según la odometría, el filtro hace un ciclo completo:

`MOVIMIENTO -> LÁSER TEÓRICO Y PESOS -> ESTIMACIÓN -> ¿PERDIDO? -> RULETA`

## PASO 1: SENSORES Y NAVEGACIÓN CHOCA-GIRA

Antes de programar el filtro se mira qué dan los sensores. El láser (`HAL.getLaserData()`) da 180 distancias, más o menos una por grado, desde la derecha del robot (índice 0) hasta la izquierda (índice 179), con un alcance de 0,08 a 10 m; el índice 90 es el frente. La odometría (`HAL.getOdom()`) tiene ruido, así que de ella solo se usa cuánto cambia entre dos lecturas, nunca su valor absoluto.

La navegación es un choca-gira con dos estados, `AVANZAR` y `GIRAR`. En `AVANZAR` el robot va recto a 0,3 m/s vigilando los rayos del frente. Si alguno ve algo a menos de 0,5 m, elige un giro aleatorio de entre 60º y 180º, a la izquierda o a la derecha, y pasa a `GIRAR`, donde gira sobre sí mismo a 0,5 rad/s. Lo girado se mide con la odometría, normalizando cada incremento para que el paso de 180º a −180º no cuente como una vuelta entera. El robot vuelve a avanzar cuando ha girado lo previsto y además tiene el frente libre. Como el ángulo y el sentido del giro son aleatorios, no repite siempre el mismo recorrido y acaba pasando por toda la casa.

## PASO 2: MAPA Y PARTÍCULAS

El mapa es una imagen de 1012 x 1012 píxeles con el suelo en blanco y las paredes, los muebles y el exterior de la casa en negro. Se carga con `WebGUI.getMap()` y se guarda en una matriz `libre`, que vale True donde hay suelo. Para pasar de metros a píxeles no se usa `poseToMap`, que convierte un punto en cada llamada y sería muy lento con miles de puntos. En su lugar se pasan tres esquinas de la imagen al mundo con `WebGUI.mapToPose` y de ahí se saca dónde cae el píxel (0, 0), en el punto (5.7, -4.2), y cuánto se avanza por cada píxel, 0,99 cm. Con esa matriz y su inversa, `mapa_a_mundo` y `mundo_a_mapa` convierten arrays enteros de puntos a la vez, y `es_libre(x, y)` dice si un punto del mundo cae en suelo.

Cada partícula es una fila `[x, y, yaw, peso]` de un array de numpy. Al principio no se sabe nada, así que se reparten 1000 partículas de forma uniforme por el suelo de la casa: se eligen píxeles de suelo al azar, cada partícula se coloca en un sitio al azar dentro de su píxel, con orientación al azar, y todas tienen el mismo peso. Se dibujan con `WebGUI.showParticles`, que usa el cuarto valor como opacidad. La partícula más probable sale opaca, más oscura, y las menos probables, más claras. Los pesos son muy pequeños (1/1000 al principio), así que se manda el peso dividido entre el mayor, con un mínimo de 0,2 para que las menos probables se vean claras pero no desaparezcan. Las que están dentro de una pared, con peso 0, no se dibujan.

### Problemas y soluciones

- La nube no sale centrada en el dibujo del robot: el visor coloca la esquina del icono del robot en su posición y no su centro, así que los robots se dibujan desplazados hacia arriba a la izquierda y la nube parece quedar abajo a la derecha. Las partículas sí se dibujan en su sitio.

## PASO 3: MODELO DE MOVIMIENTO

Cada vez que, según la odometría, el robot ha avanzado 10 cm o ha girado 10º desde la última actualización, se mueven todas las partículas. El incremento de la odometría se expresa respecto al robot: cuánto ha avanzado, cuánto se ha desplazado hacia su izquierda y cuánto ha girado. Cada partícula aplica ese movimiento según su propia orientación: si el robot avanza 10 cm, una partícula que mira hacia arriba sube 10 cm y otra que mira a la izquierda se desplaza 10 cm a la izquierda. A cada una se le suma un ruido gaussiano proporcional al movimiento (un 10 % del avance, un 5 % hacia los lados, un 20 % del giro y 0,1 rad por metro avanzado), así que cada partícula prueba una versión algo distinta del movimiento. Las que acaban dentro de una pared o fuera del mapa reciben peso 0.

### Problemas y soluciones

- La nube se quedaba atrás en los giros: para probar el modelo de movimiento se colocaron todas las partículas encima del robot y se movieron solo con la odometría, sin láser. En los tramos rectos la nube seguía al robot a 1-8 cm, pero después de cada giro se quedaba corta: en un giro de 119º según la odometría, el robot había girado en realidad unos 134º. La odometría mide entre un 11 y un 15 % menos de giro del que hace el robot, hacia los dos lados, así que se multiplica su giro por 1,13. Es una calibración que se hizo con la pose real antes de usar el filtro. Con ella, después de cada giro el error de la nube se queda en unos ±5º, dentro de su dispersión, cuando antes llegaba a 15º en un solo giro.

## PASO 4: MODELO SENSORIAL

Para cada partícula se calcula el láser teórico, es decir, lo que mediría el láser si el robot estuviera en esa partícula. Desde la posición del láser, 13,9 cm por delante de la partícula según su orientación, se avanza por cada rayo de 2 en 2 cm hasta tocar un píxel negro del mapa o llegar a 10 m. En vez de los 180 rayos se usan 19, uno cada 10º, que bastan para reconocer el sitio. Todas las partículas se calculan a la vez con numpy, en una matriz de partículas x rayos.

Después se compara el láser real con el teórico de cada partícula. El error de cada rayo es la diferencia entre los dos, y la verosimilitud de la partícula es `e^(-media(error²) / (2σ²))`, con σ = 0,15 m. El exponente es negativo, así que la verosimilitud siempre queda entre 0 y 1: vale 1 si el láser encaja perfecto y se acerca a 0 si no encaja. Se usa la media de los errores y no la suma para que el exponente no se dispare. El peso nuevo de cada partícula es el anterior por su verosimilitud, normalizado para que todos sumen 1.

### Problemas y soluciones

- El láser teórico era lento: calculando todos los rayos de todas las partículas hasta el final, era la parte más lenta del filtro. Ahora se lleva una lista de los rayos que aún no han chocado y en cada paso se quitan los que chocan, así que cada vez quedan menos rayos que calcular. El resultado es el mismo y es mucho más rápido.

- Algunos rayos no encajaban con el mapa aunque la partícula estuviera bien: en la prueba de la pose inicial, dos rayos fallaban mucho. A +20º el láser real chocaba a 4,18 m y en el mapa no había nada hasta 6,48 m, y a +60º llegaba a 2,84 m mientras que el mapa tenía un obstáculo a 1,72 m, seguramente un mueble por debajo del cual pasa el láser. Esos dos rayos subían el error medio de unos 3 cm a 0,21 m. Como el error va al cuadrado, un rayo así podía hundir el peso de la partícula buena, así que se limita el error de cada rayo a 0,5 m (`ERROR_MAX`): un rayo que falla penaliza, pero, falle lo que falle, cuenta como 0,5 m. Con el tope, la verosimilitud más baja posible es 0,004, así que nunca sale 0.

## PASO 5: REMUESTREO POR RULETA Y ESTIMACIÓN

Después de pesar las partículas se crea una nueva generación con el algoritmo de la ruleta. Cada partícula ocupa en la ruleta un trozo proporcional a su peso y se tiran tantas bolas al azar como hijos se quieren: cada bola que cae en el trozo de una partícula le da un hijo. Así, las partículas más probables tienen más hijos y las menos probables menos, o ninguno. Cada hijo se separa un poco de su padre, unos 5 cm y 3º, para que no sean copias exactas; todos empiezan con el mismo peso y los que caen en una pared tienen peso 0.

Con la ruleta, las partículas se agrupan en las zonas de la casa que encajan con el láser y en pocas actualizaciones acaban juntándose encima del robot. Después lo siguen también en los giros.

Para estimar la posición se usa la partícula de más peso: después de pesar las partículas, y antes de la ruleta, se toma la que mejor encaja con el láser y su pose (x, y y orientación) es la estimación. Se dibuja con `WebGUI.showPosition`: en el visor es el robot de la flecha verde, y el de la flecha roja es el robot real.

También se probó la media ponderada de todas las partículas. En la media, la x y la y se promedian de forma normal, pero el ángulo no, por la circularidad: 179º y −179º apuntan casi al mismo sitio y su media normal da 0º, que es la dirección contraria. Por eso cada ángulo se convertía en un vector (cos, sin), se sumaban con sus pesos y se tomaba el ángulo de la suma con atan2; con 179º y −179º sale 180º.

### Problemas y soluciones

- La media caía entre los grupos de partículas: mientras la nube estaba partida en varios grupos, al empezar o al perderse, la media caía en medio de ellos y podía quedar incluso dentro de una pared. Tenía entre 0,88 y 2,41 m de error, frente a 0,03-0,87 m de la mejor partícula. Ya localizado, las dos se quedaban a pocos centímetros del robot. En la versión final me quedo solo con la partícula más probable, que siempre es una posición posible.

## PASO 6: NÚMERO DE PARTÍCULAS VARIABLE Y RELOCALIZACIÓN

Esta es la parte adaptativa del AMCL: el número de partículas no es fijo, y cuando no se sabe nada tiene que haber más. En cada actualización se mide la dispersión de la nube, la distancia media de las partículas a su centro. Si la nube está junta se usan 200 partículas (`N_MIN`), si la dispersión llega a 1 m se usan 1000 (`N_MAX`), y entre medias un número proporcional; la ruleta genera esa cantidad de hijos. Al empezar hay 1000 partículas y, una vez localizado, unas 300.

El filtro también tiene que darse cuenta de cuándo no sabe dónde está. Si la nube está en un sitio equivocado, ni la mejor partícula encaja con el láser y su verosimilitud se queda baja. Por eso en cada actualización se calcula una media suavizada de la verosimilitud máxima, `v_media`, y si baja de 0,2 se da por perdido: se descartan todas las partículas y se vuelven a repartir 1000 por toda la casa, como al principio. Después, `v_media` vuelve a 1 para darle tiempo a encontrar al robot.

### Problemas y soluciones

- Una lectura mala no debía hacerlo saltar: aun bien localizado, la verosimilitud máxima baja a veces de golpe; cerca de la mesa del comedor llegó a bajar a 0,22. Si se decidiera con una sola lectura, se daría por perdido sin estarlo. Por eso se usa la media suavizada: cada lectura nueva solo mueve la media un 10 % (`SUAVIZADO = 0.1`), y hacen falta unas 15 lecturas malas seguidas para que baje de 0,2.

## PRUEBAS

Con las velocidades por defecto (0,3 m/s y 0,5 rad/s) el robot se localiza en pocos segundos: las partículas pasan de 1000 a unas 280-300, la dispersión baja a 0,10-0,13 m y la flecha verde queda encima de la roja. En las pruebas a esta velocidad no se perdió ninguna vez, y cuando se midió con la pose real, la mejor partícula estaba a 1-11 cm del robot.

Para ver si el sistema es robusto repetí la prueba con las dos velocidades dobladas (0,6 m/s y 1 rad/s), sin cambiar nada más del filtro. Al principio se localizó igual de rápido, pero después se perdió en el comedor. El aviso de robot perdido salió tres veces seguidas: la primera porque perdió al robot, y la segunda y la tercera porque, al repartir las partículas, la nube se juntó en otras habitaciones. Desde que se perdió la primera vez hasta que se volvió a localizar bien después de la tercera, pasaron aproximadamente 20 segundos.

## VÍDEOS

### Velocidades por defecto

[Grabación de pantalla desde 2026-12-04 17-58-44.webm](https://github.com/user-attachments/assets/b0f3b4cd-ba79-4568-a03a-9f27f184b909)

### Velocidades dobladas

[Grabación de pantalla desde 2026-12-04 18-01-04.webm](https://github.com/user-attachments/assets/4015af6e-a38a-430f-9e08-775d9078c7ef)
