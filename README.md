# Micropato Skater (skater micro-duck)

![Micropato Skater](video/portada.jpg)

**Estos cerebros no los hizo un laboratorio: los hicimos personas como nosotros\*, con una placa de video casera y horas de prueba y error. Si ahora gente como nosotros puede hacer cerebros para robots, va a saltar la ficha.**

\* ODD. Hacemos muchas cosas, pero a los fines del punto que queremos marcar: 3D, cine, diseño, publicidad, ciencias de la conducta, propaganda política, etc.

![Pato en skate, parte 1](video/parte1.gif)
![Pato en skate, parte 2](video/parte2.gif)
![Pato en skate, parte 3](video/parte3.gif)
![Pato en skate, parte 4](video/parte4.gif)

[Ver video](video/pato-skate.mp4)

[10/12/26, 15:54]  Fabri: hay truco igual... la prueba no la tira tan bien.. ahi tiene una ayudin de animacion .. pero lo tira igual aunque no tan guau... y se sube, patea y dobla


> **Experimental e inacabado.** Esto es un cuaderno de pruebas, no una librería terminada. Muchos cerebros son intentos intermedios, algunos andan mal, los nombres son los que les fuimos poniendo mientras entrenábamos y la documentación está incompleta. Se comparte tal cual, sin garantías.

Cerebros (redes neuronales de control) para el **Microduck**, un pato robot chico, andando en skate en simulación MuJoCo. Se entrenaron con aprendizaje por refuerzo (PPO) en MuJoCo y en Isaac Lab, en Kaggle, Colab y una RTX 3070.

## El cerebro principal

`cerebros/principal/andar.onnx` es el que mejor anda y dobla en la tabla (internamente «andar-d6t1»; es el mismo archivo que `cerebros/skate/andar-d6t1.onnx`). Curvas de radio aproximado 1,9 a 2,6 m.

No funciona solo: se suma a un cerebro base que mantiene al pato parado.

```
acción = velstand(obs61) + 0.3 · clip(andar(obs67), -4, 4)
```

- `cerebros/principal/velstand.onnx`: el cerebro base (pararse y caminar) del Microduck.
- `cerebros/principal/andar.onnx`: la corrección para andar y doblar en skate.

## El resto

- `cerebros/skate/`: todos los otros cerebros de skate (`.onnx`) más las pistas y escenas MuJoCo (`.xml`, `.json`) que usa la página. Variantes de andar, bajadas, ollie, patada, subir a la tabla, `unico-*` (intentos de un solo cerebro que haga todo) y `maestro-*`.
- `cerebros/que-andan/`: respaldos de cerebros que sí funcionan en Isaac Lab (`.pt` de PyTorch/rsl_rl): subir a la tabla de frente y de espaldas, quedarse parado arriba, patear, subir y andar. Su `LEEME.txt` explica cada uno.
- `NOMBRES.md`: la lista de nombres con qué hace cada cerebro y si usa «mano» (una ayuda externa que lo sostiene durante el entrenamiento).

## Créditos y licencias

- El robot es el [Microduck de Pollen Robotics](https://github.com/pollen-robotics/microduck); el modelo, su cerebro base y sus licencias son de ellos.
- El entrenamiento parte de [humanoid_skateboarding](https://github.com/TeleHuman/humanoid_skateboarding) (licencia CC BY-NC 4.0: **uso no comercial**), sobre [mjlab](https://github.com/mujocolab/mjlab) y [rsl_rl](https://github.com/leggedrobotics/rsl_rl).
- Por eso estos cerebros se comparten también para **uso no comercial** (CC BY-NC 4.0), citando a los proyectos de arriba.
