# DroneSwarm

![Simulación de un enjambre de drones distribuido con ROS 2 y RViz2: 30 drones reproduciendo una mano](docs/img/portada.png)

Enjambre de drones simulados sobre ROS 2 que, sin coordinador central, replica en tiempo real la forma de una mano. Cada dron es un proceso independiente que solo conoce la mano objetivo y el estado que publican sus vecinos, y se mueve por descenso de gradiente sobre una teselación de Voronoi centroidal (CVT) hasta que el enjambre cubre la mano de forma uniforme. Si un dron cae, los demás se reparten su hueco; si llega uno nuevo, el enjambre le hace sitio.

El proyecto tiene dos ramas que resuelven la red de forma distinta, con el mismo código de drones y cliente:

- **`zenoh-version`** (esta): `rmw_zenoh_cpp` con un router de Zenoh en el cliente y otro en el host del servidor, unidos por TCP sobre Tailscale. No hay overlay ni multicast.
- **`main`**: DDS (Fast DDS, el RMW por defecto de ROS 2) sobre un overlay VXLAN de capa 2 montado encima de Tailscale.

La comparación entre las dos está en `docs/adr/0002-zenoh-con-routers-sobre-tailscale.md`.

## Índice

- [Cómo funciona](#cómo-funciona)
- [Arquitectura](#arquitectura)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Requisitos e instalación](#requisitos-e-instalación)
- [Configuración de cada máquina: la `.env`](#configuración-de-cada-máquina-la-env)
- [Probar todo en una sola máquina](#probar-todo-en-una-sola-máquina)
- [Comandos](#comandos)
- [Parámetros](#parámetros)
- [Despliegue distribuido](#despliegue-distribuido)
- [Comportamiento ante fallos](#comportamiento-ante-fallos)
- [Tests](#tests)
- [Solución de problemas](#solución-de-problemas)
- [Documentación](#documentación)
- [Licencia](#licencia)

## Cómo funciona

1. **La mano.** El cliente publica los 21 landmarks de una mano (la topología de MediaPipe), ya convertidos a metros en el frame `map`. Hoy la mano la genera la mano falsa (`fake_hand`): estática o abriendo y cerrando el puño en bucle. El nodo de visión con cámara (OpenCV + MediaPipe) está previsto pero no implementado.
2. **El dominio.** Por la red solo viajan esos 21 puntos. Cada dron reconstruye por su cuenta el dominio a cubrir, densificando los huesos y la palma en una nube de muestras separadas `sample_spacing` (2 cm). La densificación es determinista: con los mismos landmarks, todos los drones obtienen exactamente el mismo dominio (ADR 0001).
3. **La celda.** Cada dron calcula su celda: las muestras del dominio que tiene más cerca que a cualquier vecino, con la posición de cada vecino proyectada por dead reckoning desde su último estado recibido. Una muestra equidistante de dos drones pertenece al de `drone_id` menor, así que dos drones nunca reclaman el mismo espacio.
4. **El paso.** Cada tick (20 Hz) el dron avanza una fracción `alpha` hacia el centroide de su celda, limitado a `v_max`. Iterado en todos los drones, es el algoritmo de Lloyd: el enjambre converge a una teselación de Voronoi centroidal, que reparte los drones de forma uniforme sobre la mano. Si su celda está vacía, el dron se dirige a la muestra más cercana.
5. **La seguridad.** Antes de aplicarse, cada paso se recorta para que quede dentro de la propia celda de Voronoi del espacio completo, encogida `r_safe / 2` a cada lado de cada bisector. Así dos drones nunca bajan de `r_safe` (0.3 m). Cada vecino aporta el bisector de su última posición recibida y el de su posición proyectada por dead reckoning, y un dron que ya está demasiado cerca de otro solo puede alejarse de él.
6. **El estado.** Cada dron publica en `/swarm/state` su id, un uuid de instancia, su posición y su velocidad. La vista del enjambre, en el cliente, los agrupa en un único `MarkerArray` para RViz2.

Además:

- **Spawn y ruptura de simetría:** sin spawn explícito, cada dron arranca en anillos de 16 posiciones alrededor del origen (radio 5 m, +1,5 m por anillo, a 0,5 m de altura), según su `drone_id`. Al spawn, explícito o no, se le suma un desplazamiento de 5 cm en una dirección derivada del id (espiral áurea), para que dos drones lanzados en el mismo punto se separen.
- **Drones caídos:** un vecino del que no llega estado en `neighbor_timeout` (0.5 s) deja de contar, y los demás se reparten su parte de la mano. Se detecta con un timeout en la aplicación, no con QoS del middleware.
- **Relojes no sincronizados:** el dead reckoning usa el instante de recepción local, nunca el timestamp del emisor.
- **`drone_id` duplicado:** si un dron recibe estado con su mismo id y otro uuid de instancia, termina con un error fatal. Normalmente los dos procesos afectados lo detectan y terminan.
- **Sin mano:** el dron espera quieto en su spawn hasta que llega la primera mano. Si la mano deja de llegar, mantiene la última.

Las fórmulas (descenso de gradiente, CVT, capa de seguridad) y la justificación de la red están en `docs/teoria.md`.

## Arquitectura

```
  Cliente (portátil)                      Servidor (host)
 ┌─────────────────────┐                 ┌──────────────────────────┐
 │ fake_hand ─┐        │                 │                          │
 │ swarm_view ├─ peer ─┤                 │      router del host     │
 │ RViz2 ─────┘        │   Tailscale     │   (escucha en TCP 7447)  │
 │   router del cliente├──── TCP 7447 ──►│                          │
 └─────────────────────┘                 └──────▲────────────▲──────┘
                                                │ client     │ client
                                    red interna │            │
                                        de VMs  │            │
                                         ┌──────┴──┐    ┌────┴────┐
                                         │  VM 1   │    │  VM 2   │
                                         │ drones  │    │ drones  │
                                         └─────────┘    └─────────┘
```

- **Cliente:** publica la mano y visualiza el enjambre (mano falsa, vista del enjambre y RViz2). Su router conecta al del servidor por la IP de Tailscale; sus nodos abren la sesión en modo peer contra el router local.
- **Servidor:** un host con varias máquinas virtuales, cada una con uno o varios drones. El router del host escucha en TCP 7447; los drones de las VMs abren su sesión en modo client contra él, por la red interna del hipervisor. Cada dron es un proceso lanzado a mano con su `drone_id`; no hay contenedores, orquestador ni coordinador.

El descubrimiento no depende del multicast: cada sesión conoce de antemano el endpoint de su router, y todo viaja por TCP unicast, que es lo que Tailscale transporta.

### Topics

| Topic | Tipo | Publica | Contenido | QoS |
|---|---|---|---|---|
| `/hand/landmarks` | `swarm_interfaces/HandLandmarks` | cliente | 21 landmarks en metros, frame `map` | RELIABLE, TRANSIENT_LOCAL, KEEP_LAST(1) |
| `/hand/markers` | `visualization_msgs/MarkerArray` | cliente | la mano objetivo, para RViz2 | por defecto |
| `/swarm/state` | `swarm_interfaces/DroneState` | cada dron | `drone_id`, uuid de instancia, posición, velocidad, timestamp | BEST_EFFORT, KEEP_LAST(10) |
| `/swarm/markers` | `visualization_msgs/MarkerArray` | cliente (vista del enjambre) | el enjambre entero, a ritmo fijo | por defecto |

Como `/hand/landmarks` es TRANSIENT_LOCAL, un dron que arranca tarde recibe la última mano nada más conectarse, siempre que el publicador de la mano siga vivo.

La mano se coloca en el plano YZ del frame `map`: la x de la imagen va al eje Y, la y de la imagen al −Z (hacia arriba) y la profundidad al eje X. RViz2 (con Fixed Frame `map`) muestra `/hand/markers` y `/swarm/markers`; cada dron se dibuja como una esfera de 0,3 m con su id.

## Estructura del repositorio

```
src/
  swarm_interfaces/   mensajes HandLandmarks y DroneState
  swarm_drone/        dron en C++: DroneController (sin ROS) y el nodo drone_<id>
  swarm_client/       cliente en Python: mano falsa, vista del enjambre, conversión de landmarks y config de RViz2
scripts/
  zenoh_config.py     construye la configuración de Zenoh de la máquina a partir de la .env
  launch_swarm.sh     lanza N drones en segundo plano
  test/               tests de zenoh_config.py
docs/
  teoria.md           fundamentos: Zenoh y su topología, descenso de gradiente, CVT, capa de seguridad
  adr/                decisiones de arquitectura
.env.example          plantilla de la configuración de red de cada máquina
GLOSSARY.md           vocabulario del proyecto
pixi.toml             dependencias y tareas
```

Toda la lógica del dron vive en `DroneController`, una clase C++ sin dependencias de ROS; el nodo ROS es una capa fina que traduce mensajes y temporizadores. Eso permite probar varios drones en un mismo proceso, unidos por un bus falso.

## Requisitos e instalación

- **Linux x86-64.** Es la única plataforma declarada en `pixi.toml`.
- **[pixi](https://pixi.sh)** en cada máquina que ejecute algún proceso: el cliente, el host del servidor y cada VM. Pixi instala todo lo demás en un entorno aislado desde RoboStack y conda-forge: ROS 2 Lyrical (`ros-lyrical-desktop`, con RViz2), `rmw_zenoh_cpp`, colcon, CMake, Ninja y los compiladores. No hace falta tener ROS 2 instalado en el sistema.
- **Para el despliegue distribuido**, además: Tailscale en el cliente y en el host del servidor (en el mismo tailnet; las VMs no lo necesitan) y un hipervisor con una red interna entre el host y sus VMs (por ejemplo, la red `default` de libvirt, con el host en `192.168.122.1`).

En cada máquina:

```bash
git clone -b zenoh-version https://github.com/davd-snchz/DroneSwarm.git
cd DroneSwarm
cp .env.example .env    # y rellénala (ver la sección siguiente)
pixi run build          # instala el entorno la primera vez y compila con colcon
```

Todas las tareas de pixi cargan `install/setup.sh` y fijan `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, así que hay que compilar antes de lanzar nada y no hace falta exportar el RMW. Para un shell con el entorno ya activado: `pixi shell` (los comandos `ros2` lanzados desde ahí no aplican la `.env`; para eso están las tareas).

## Configuración de cada máquina: la `.env`

Cada máquina declara su papel en una `.env` en la raíz del repositorio, que no se versiona. `scripts/zenoh_config.py` la lee y construye con ella `ZENOH_CONFIG_OVERRIDE` para el router y para las sesiones de los nodos; las tareas de pixi que lanzan nodos o el router pasan por él. La plantilla `.env.example` explica cada clave.

| Clave | Para qué sirve | Hace falta con |
|---|---|---|
| `ROL` | Papel de la máquina: `cliente`, `torre` (host del servidor) o `vm` | todas |
| `TORRE_TAILSCALE_IP` | IP de Tailscale del host del servidor (`tailscale ip -4` en él), a la que conecta el router del cliente | `ROL=cliente` |
| `TORRE_IP_VMS` | IP del host vista desde las VMs (en libvirt, `ip -4 addr show virbr0` en el host) | `ROL=vm` |

Lo que resulta en cada papel (peer y client son los modos de sesión de Zenoh):

| `ROL` | Router | Sesiones de los nodos |
|---|---|---|
| `cliente` | escucha en TCP 7447 y conecta a `TORRE_TAILSCALE_IP:7447` | peer, contra `127.0.0.1:7447` |
| `torre` | solo escucha en TCP 7447, en todas las interfaces | peer, contra `127.0.0.1:7447` |
| `vm` | no hay (`pixi run router` se niega a arrancar) | client, contra `TORRE_IP_VMS:7447` |

Para ver la configuración resultante sin lanzar nada:

```bash
pixi run zenoh-config
```

Si falta la `.env`, falta una clave, el `ROL` no es válido o una IP está mal formada, esta tarea y todas las que lanzan nodos terminan con un mensaje que nombra el problema. La `.env` admite comentarios con `#`, comillas y el prefijo `export`. Las IPs deben ser IPv4: el router escucha en `0.0.0.0`.

## Probar todo en una sola máquina

Con `ROL=torre` se puede lanzar el enjambre entero en una sola máquina: su router solo escucha y las sesiones locales van contra él. También vale `ROL=cliente` con el valor de la plantilla en `TORRE_TAILSCALE_IP`; el router seguirá intentando conectar a esa IP, pero funciona igual para las sesiones locales. Cada comando en su propia terminal, el router primero:

```bash
pixi run router                 # router de Zenoh local
pixi run fake-hand animated     # la mano, abriendo y cerrando el puño
scripts/launch_swarm.sh 5       # drones 0..4 en segundo plano (logs en log/drones/)
pixi run swarm-view             # agrupa el estado de los drones para RViz2
pixi run rviz                   # en Arch y similares: pixi run rviz-arch
```

En RViz2 se ve la mano objetivo y los drones convergiendo sobre ella. Con muchos drones conviene agrandar la mano, porque dos drones nunca se acercan a menos de `r_safe`: por ejemplo `pixi run fake-hand animated "-p scale:=10.0 -p height:=5.0"` para 40 drones (al agrandar la mano hay que subirla, o la muñeca queda bajo el suelo), que es lo que lanza `launch_swarm.sh` sin argumentos (con la escala por defecto no caben).

## Comandos

### Tareas de pixi

Las que lanzan nodos o el router aplican la configuración de Zenoh del `ROL` de la `.env`.

| Comando | Qué hace |
|---|---|
| `pixi run build` | Compila el workspace con `colcon build --symlink-install`. |
| `pixi run test` | Compila y ejecuta todos los tests (gtest del dron, pytest del cliente y de la configuración de Zenoh). |
| `pixi run test-config` | Solo los tests de la configuración de Zenoh, sin compilar ni usar ROS. |
| `pixi run zenoh-config` | Muestra la configuración de Zenoh que resulta de la `.env`, sin lanzar nada. |
| `pixi run router` | Lanza el router de Zenoh (`rmw_zenohd`). Va antes que los demás procesos; con `ROL=vm` se niega a arrancar. |
| `pixi run drone <id> ["<params>"]` | Lanza el dron `<id>` (nodo `drone_<id>`). `<params>` son parámetros ROS extra, p. ej. `"-p spawn_x:=1.0 -p spawn_y:=0.0 -p spawn_z:=1.0"`. |
| `pixi run fake-hand [static\|animated] ["<params>"]` | Publica la mano falsa, estática (por defecto) o animada. |
| `pixi run swarm-view ["<params>"]` | Lanza la vista del enjambre, que publica `/swarm/markers`. |
| `pixi run rviz` | Abre RViz2 con la configuración del proyecto (`src/swarm_client/config/swarm.rviz`). |
| `pixi run rviz-arch` | Igual, para sistemas con un Mesa más nuevo que el del entorno (p. ej. Arch): fuerza X11 y precarga `/usr/lib/libdrm.so.2` y `/usr/lib/libdrm_amdgpu.so.1` del sistema (pensado para GPUs AMD). |

### Scripts

| Script | Qué hace |
|---|---|
| `scripts/launch_swarm.sh [N] [primer_id]` | Lanza `N` drones (40 por defecto) con ids consecutivos desde `primer_id` (0 por defecto), en segundo plano y con los parámetros por defecto. Deja un log por dron en `log/drones/` (o en `$LOG_DIR`, relativo al directorio actual) y los cierra todos al salir (Ctrl+C incluido). |
| `pixi run python scripts/zenoh_config.py [--env RUTA] show` | Lo mismo que `pixi run zenoh-config`; `--env` lee otra `.env` en lugar de la de la raíz. |
| `pixi run python scripts/zenoh_config.py [--env RUTA] exec router\|session -- <cmd>` | Lanza `<cmd>` con la configuración de Zenoh del router o de las sesiones. Es lo que usan las tareas de pixi, y sirve para depurar con la configuración correcta, p. ej. `… exec session -- ros2 topic echo /swarm/state`. Sobrescribe cualquier `ZENOH_CONFIG_OVERRIDE` que hubiera en el entorno. |

## Parámetros

Se pasan como parámetros ROS en el último argumento de la tarea, entre comillas: `pixi run drone 3 "-p r_safe:=0.4 -p v_max:=1.0"`.

### Dron (`pixi run drone`)

| Parámetro | Por defecto | Descripción |
|---|---|---|
| `drone_id` | — | Identificador del dron, único en todo el enjambre (lo fija el primer argumento de la tarea). |
| `spawn_x`, `spawn_y`, `spawn_z` | derivado del id | Spawn en metros (más el desplazamiento de 5 cm de la ruptura de simetría). Se fijan los tres o ninguno; sin ellos, dos ids distintos nunca comparten spawn. |
| `rate_hz` | 20.0 | Frecuencia del bucle de control y de publicación de estado. |
| `alpha` | 0.5 | Fracción del camino hacia el centroide que se avanza en cada paso. Debe estar en (0, 2). |
| `v_max` | 1.5 | Velocidad máxima, en m/s. |
| `sample_spacing` | 0.02 | Distancia entre muestras al densificar el dominio, en metros. |
| `r_safe` | 0.3 | Separación mínima entre dos drones, en metros. |
| `neighbor_timeout` | 0.5 | Segundos sin estado tras los que un vecino se da por caído. |

### Mano falsa (`pixi run fake-hand`)

| Parámetro | Por defecto | Descripción |
|---|---|---|
| `mode` | `static` | `static` o `animated` (lo fija el primer argumento de la tarea). |
| `period` | 4.0 | Segundos que dura un ciclo de abrir y cerrar el puño, en modo animado. |
| `scale` | 4.0 | Ancho en metros de la imagen de la cámara simulada. La mano ocupa algo más de un tercio de ese ancho y algo más de la mitad del alto: con 4.0 mide unos 1,4 × 2,4 m. |
| `height` | 2.5 | Altura en metros del centro de la imagen. Con los valores por defecto, la muñeca queda a ~1,1 m y las puntas de los dedos a ~3,5 m. |
| `rate_hz` | 10.0 | Frecuencia de publicación. |

### Vista del enjambre (`pixi run swarm-view`)

| Parámetro | Por defecto | Descripción |
|---|---|---|
| `drone_timeout` | 0.5 | Segundos sin estado tras los que un dron deja de dibujarse. |
| `rate_hz` | 30.0 | Frecuencia de publicación de `/swarm/markers`. |

## Despliegue distribuido

Cada máquina con su `.env` rellenada y el proyecto compilado. Cada proceso en su propia terminal; en cada extremo, el router primero.

### 1. Cortafuegos del host del servidor

Hay que abrir **TCP 7447**, el puerto del router, en dos interfaces: la de Tailscale (`tailscale0`), por la que llega el router del cliente, y la de la red interna de las VMs (en libvirt, `virbr0`), por la que llegan los drones. Con UFW:

```bash
sudo ufw allow in on tailscale0 to any port 7447 proto tcp
sudo ufw allow in on virbr0 to any port 7447 proto tcp
```

Si no hay cortafuegos activo (`sudo ufw status`, `sudo nft list ruleset`), no hace falta nada, pero conviene comprobarlo en lugar de suponerlo. Como el router escucha en todas las interfaces, no abras el puerto en las demás (por ejemplo, la de la LAN de casa).

El cliente no necesita abrir ningún puerto: nadie se conecta a él. Su router también escucha en el 7447, así que en una red ajena conviene que el cortafuegos del portátil no acepte conexiones entrantes a ese puerto. Si las ACLs del tailnet están restringidas, tienen que permitir al cliente conectar por TCP al puerto 7447 del host del servidor.

### 2. Host del servidor (`ROL=torre`)

```bash
pixi run router
```

El router del host solo escucha; no necesita la IP del cliente, que cambia con la red. El host no ejecuta drones, aunque podría: sus nodos irían en modo peer contra este router.

### 3. Cada VM (`ROL=vm`)

```bash
pixi run drone 3                          # un dron
scripts/launch_swarm.sh 10 100            # drones 100..109 de golpe
```

En las VMs no hay router. Si el router del host aún no está, los drones esperan a que arranque. Varios drones conviven en la misma VM, cada uno con su nodo `drone_<id>`, pero los `drone_id` tienen que ser únicos en todo el enjambre.

### 4. Cliente (`ROL=cliente`)

```bash
pixi run router                 # conecta al router del host por Tailscale
pixi run fake-hand animated
pixi run swarm-view
pixi run rviz
```

Si el servidor aún no está, el router del cliente sigue intentando conectar. Los drones solo publican su estado: sin la vista del enjambre, RViz2 muestra la mano pero no los drones.

## Comportamiento ante fallos

### Del enjambre

Se puede comprobar con el enjambre ya formado sobre la mano, en el despliegue distribuido o en una sola máquina. Cada dron suelto, en su propia terminal.

- **Un dron cae.** Lanza `pixi run drone 99`, espera a que se coloque y ciérralo con Ctrl+C. Pasado `neighbor_timeout`, los demás lo dan por caído y se reparten su parte de la mano. Apagar una VM entera tiene el mismo efecto con todos sus drones.
- **Un dron llega tarde.** Lanza `pixi run drone 100`. Recibe la última mano nada más conectarse (si `fake-hand` sigue en marcha), se dirige a ella y el enjambre se reorganiza para hacerle sitio.
- **Dos drones en el mismo punto.** Lanza dos drones con el mismo spawn:

  ```bash
  pixi run drone 200 "-p spawn_x:=0.0 -p spawn_y:=0.0 -p spawn_z:=1.0"
  pixi run drone 201 "-p spawn_x:=0.0 -p spawn_y:=0.0 -p spawn_z:=1.0"
  ```

  La ruptura de simetría los desplaza en direcciones distintas y la capa de seguridad no deja que se acerquen a menos de `r_safe`.
- **Un `drone_id` repetido.** Lanza `pixi run drone 0` con `launch_swarm.sh` en marcha: los dos drones con id 0 terminan con un error fatal.
- **La mano deja de llegar.** Cierra `fake-hand`: los drones mantienen la última mano y siguen en su sitio. Un dron que arranque a partir de entonces se queda quieto en su spawn hasta que vuelva a publicarse una mano.

### De los routers

- **El router del cliente:** el cliente deja de ver el enjambre, pero los drones siguen viéndose a través del router del host y mantienen la última mano.
- **El router del host:** todo el servidor queda aislado. Las VMs van en modo client, así que todo su tráfico, incluido el de dos drones de la misma VM, pasa por ese router. Cada dron deja de ver a sus vecinos, los da por drones caídos y se dirige al centroide de toda la última mano que conoce; la capa de seguridad sigue activa, pero no puede separarlo de vecinos de los que no sabe nada. Es el único punto de fallo de la topología, y se acepta porque el host ya es un punto de fallo compartido por todas sus VMs (ver `docs/teoria.md`, §1, y el ADR 0002).

## Tests

```bash
pixi run test          # todo
pixi run test-config   # solo la configuración de Zenoh, sin compilar ni usar ROS
```

- **Dron (gtest):** ejercitan `DroneController` con varios drones en el mismo proceso, unidos por un bus falso (`src/swarm_drone/test/fake_bus.hpp`), y comprueban solo comportamiento observable: cobertura, separación mínima, drones caídos, dead reckoning, id duplicado…
- **Cliente (pytest):** conversión de landmarks, pose de la mano falsa y vista del enjambre.
- **Configuración de Zenoh (pytest):** lectura de la `.env` y configuración resultante para cada `ROL`, en `scripts/test/`.

## Solución de problemas

- **Una tarea termina con un error sobre la `.env`:** falta el fichero o una clave, el `ROL` no es válido o una IP está mal formada; el mensaje nombra el problema. `pixi run zenoh-config` lo comprueba sin lanzar nada.
- **Los nodos no se ven entre sí:** comprueba que el router de la máquina está lanzado (en las VMs, el del host) y que su `ROL` es el correcto.
- **El cliente no ve los drones del servidor:** comprueba que el router del cliente conecta (`TORRE_TAILSCALE_IP`, `tailscale ping` al host), que el puerto 7447 está abierto en `tailscale0` y que las ACLs del tailnet lo permiten.
- **Los drones de una VM no arrancan a moverse ni ven a nadie:** comprueba `TORRE_IP_VMS` y que el 7447 está abierto en la interfaz de las VMs (`virbr0`).
- **RViz2 no arranca o falla al abrir la ventana en Arch y similares:** usa `pixi run rviz-arch`. La tarea precarga `/usr/lib/libdrm.so.2` y `/usr/lib/libdrm_amdgpu.so.1`; con otra GPU o en otra ruta, ajusta `LD_PRELOAD` en `pixi.toml`.
- **RViz2 muestra la mano pero no los drones:** falta `pixi run swarm-view` en el cliente.
- **Los drones se amontonan o no caben:** agranda la mano (`scale`) o reduce `r_safe`.
- **Un dron termina nada más arrancar:** otro proceso usa su mismo `drone_id`, o algún parámetro no es válido: falta `drone_id` o es negativo, solo se fijan una o dos coordenadas de spawn, `alpha` fuera de (0, 2), `v_max`, `sample_spacing` o `neighbor_timeout` ≤ 0, o `r_safe` < 0. El mensaje de error lo indica. La mano falsa también falla al arrancar con un `mode` desconocido o `period` ≤ 0.

## Documentación

- `docs/teoria.md`: fundamentos teóricos (Zenoh y la topología de routers, descenso de gradiente, CVT, capa de seguridad).
- `docs/adr/`: decisiones de arquitectura, entre ellas la elección de Zenoh frente a DDS sobre VXLAN (ADR 0002).
- `GLOSSARY.md`: vocabulario del proyecto.

## Licencia

Apache License 2.0. Ver `LICENSE`.
