# Configuração de um robô - Motivação

Como podemos descrever (matematicamente) o robô no ambiente em que se encontra?
- Para determinar o progresso da tarefa/missão
- Precisamos de uma descrição do estado em que o robô se encontra (lembra o tipo de mensagem [Joint State](https://docs.ros2.org/foxy/api/sensor_msgs/msg/JointState.html))

## Tentativa 1: Descrever o estado do robô por um ponto no espaço

Pode funcionar para planejamento de caminho de robô em um _grid_
$$q = [x, y]^\top$$

![carrinho_grid](./media/robot_grid.png)

- Mas e se quiséssemos a orientação?

Em outro contexto, num manipulador robótico poderíamos usar a posição do efetuador, considerando um _grid_ 3d...
$$q = [x, y, z]^\top$$

![manipulador_duas_config](./media/robot_arm_two_config.png)

- Mas mesmo com a garra na mesma posição, o robô pode estar numa configuração diferente:

## Tentativa 2: Descrever o estado do robô usando todos os pontos do seu corpo

![multi config](./media/multi_config.png)

$$q = \begin{bmatrix}x_1 & y_1 \\ x_2 & y_2 \\ \vdots & \vdots \\ x_n & y_n \end{bmatrix}$$

- Funciona, mas temos que armazena muita coisa. (💭 imagina um paralelo que está em um savegame de jogo)
- Qual seria o tamanho de $n$, resolução e tal?
- Além disso, se formos fazer uma operação com o robô precisamos recalcular todos os pontos.

## Vamos recorrer a uma definição

> Definição (MR): A **configuração** de um robô é uma especificação completa da posição de todos os pontos do robô. O menor número $n$ de coordenadas reais necessárias para representar a configuração é o número de **graus de liberdades (dof)** do robô. O espaço $n$-dimensional contendo todas as configurações possíveis do robô é chamado **espaço de configuração ($C$-space)**. A configuração do robô é representada por um ponto no $C$-space.

Aqui, usamos $\mathcal{C}$ para definir o espaço de juntas, que será o nosso espaço de configuração mais usado, como veremos a seguir.

# Moeda solta no plano (Definindo corpos rígidos)

Queremos descrever precisamente uma moeda no plano (imagine que estamos armazenando/persistindo isso em um _savegame_ de um videogame).
- Uma opção "naive" seria armazenar todos os pontos da moeda. Teríamos uma representação completa, mas extremamente ineficiente.  Precisamos de uma representação melhor, ainda completa, mas escalável e que dê para trabalhar.
- Pensamos logo em pegar o ponto $A$ dela e descrevê-la pelo vetor do $\mathbb{R}^2$:
$$[x_A, y_A]^\top$$
- Veja que o ponto $A$ pode estar em qualquer lugar (seus componentes são parâmetros livres). Mas aí não temos a orientação da moeda, então essa representação não apresenta unicidade.
- Depois de definir $A$, vamos definir um ponto arbitrário $B$. Agora nosso vetor de variáveis passa a ser:
$$[x_A, y_A, x_B, y_B]^\top$$
- Quando fazer alguma transformação na moeda (giramos ou transladamos), os valores de $q$ não estão tão soltos quanto antes. Por ser um corpo rígido, uma equação de restrição foi adicionada:
$$d(A,B) = \sqrt{(x_A - x_B)^2 + (y_A - y_B)^2} =  d_{AB}$$
- Isso quer dizer que ao fazer uma transformação na moeda, ao mover $A$, $B$ deverá estar obrigatoriamente posicionado na borda de um círculo de raio $d_{AB}$ constante.
- Ainda assim, a moeda pode estar virada para baixo ou para cima, mesmo no plano. Nossa solução ainda não está completa e única. Vamos precisar trazer um ponto $C$. Nosso vetor de variáveis fica:
$$[x_A, y_A, x_B, y_B, x_C, y_C]^\top$$
- Por ser um corpo rígido, as distâncias $d_{AB}$, $d_{AC}$ e $d_{BC}$ entram como restrições às variáveis durante a aplicação de transformações.
Em resumo, temos $6$ variáveis, mas $3$ equações que impões restrições a essas variáveis.

💡 Podemos fazer transformações de translação e rotação no objeto (ou tentar comprimir), mas como é um **corpo rígido** as distâncias entre os três pontos se mantém. Diferentemente de uma corda ou de um travesseiro, por exemplo.

Temos a seguinte equação para Graus de Liberdade (DOF):
$$\text{graus de liberdade} = (\text{número de variáveis}) - (\text{número de equações independentes})$$

Assim, no problema da moeda no plano temos $6 - 3 = 3$, graus de liberdade. A representação compacta no $C$-space seria:
$$q = [x, y, \theta]$$

No exemplo da moeda, podemos dizer que $x$ e $y$ são respectivos ao ponto $A$ e $\theta$ é o ângulo que o vetor na direção $AB$ faz em relação ao referencial de mundo.

## Expandindo para o espaço

Vamos usar a mesma metodologia para o espaço. Como seria?

No espaço, temos $A = [x_A, y_A, z_A]^\top$, $B=[x_B, y_B, z_B]^\top$ e $C = [x_C, y_C, z_C]^\top$ e as mesmas 3 restrições de distância. Portanto, a configuração do nosso objeto seria apresentada com, **no mínimo**, $9 - 3 = 6$ parâmetros independentes.

![moeda_3d](./media/moeda_espaco.png)

$$q = [x, y, z, \phi, \theta, \gamma]^\top$$

# No contexto de um robô

> **💭 Lembrando...**  Definição (MR): Um robô é caracterizado por uma série de corpos rígidos (elos/links) interligados por articulações (juntas/joints)

![turtlebot_tf](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/_images/isim_4.5_ros_tut_gui_ros2_tf_viewer_example.png)

![manipulador_tf](https://ros-learnings.hashnode.dev/_next/image?url=https%3A%2F%2Fcdn.hashnode.com%2Fres%2Fhashnode%2Fimage%2Fupload%2Fv1685691425941%2F7ec4191c-d078-42b4-aa6f-6e8962bb2e52.png&w=1200&q=75)

Para um robô em geral: $\text{graus de liberdade} = (\text{soma das liberdades dos corpos}) - (\text{soma de restrições independentes})$

Um corpo livre no espaço teria 6 graus de liberdade, mas as juntas **restringem** sem movimento, reduzindo os graus de liberdade em geral:

![tipos_juntas](./media/tipos_juntas.png)

| Tipo de junta  | dof $f$ | Restrições $c$ (plano) | Restrições $c$ (Espaço) |
|----------------|---------|------------------------|-------------------------|
| Rotacional (R) | 1       | 2                      | 5                       |
| Prismática (P) | 1       | 2                      | 5                       |
| Helical (H)    | 1       | N/A                    | 5                       |
| Cilíndrica (C) | 2       | N/A                    | 4                       |
| Universal (U)  | 2       | N/A                    | 4                       |
| Esférica (S)   | 3       | N/A                    | 3                       |

## Fórumla de Grübler

> Proposição (MR): Considere um mecanismo consistindo de $N$ _links_, onde o chão é também considerado um _link_. Seja $J$ o número de juntas, $m$ o número de graus de liberdade de um corpo rígido ($m = 3$ para mecanismos planares e $m = 6$ para mecanismos espaciais), seja $f_i$ o número de liberdades providos pela junta $i$, e $c_i$ o número de restrições providas pela junta $i$, em que $f_i + c_i = m$ para todo $i$. Então a fórmula de Grübler para o número de graus de liberdade do robô é:
> $$\text{dof} = m(N - 1) - \sum_{i = 1}^J c_i = m(N - 1 - J) + \sum_{i = 1}^J f_i$$

# Uma descrição mais aprodundada

A topologia estuda propriedades que não mudam quando o espaço é deformado, se preocupa com "buracos" ou barreiras intransponíveis.

Podemos encarar como uma generalização da geometria, não se importando com distâncias, ângulos e áreas.
- Um círculo e um quadrado são diferentes na geometria, mas iguais na topologia.

![topologia](media/topologia.png)

- O trabalho [Topology of robot motion planning](https://math.uchicago.edu/~shmuel/AAT-readings/Robotics/Farber%20robotics%20survey.pdf) associa um invariante numérico $\text{TC}(X)$, para um espaço topológico de caminho conectado $X$, para medir a "complexidade do problema de navegação em $X$". 
- O livro [An Introduction to Manifolds](https://link.springer.com/book/10.1007/978-1-4419-7400-6) é bastante citado nos materiais de robótica como leitura aprofundada suplementar.

# Espaço de trabalho

> Definição (MR): The task space is a space in which the robot’s task can be naturally expressed

> Definição (MR): The workspace is a specification of the configurations that the end-effector of the robot can reach. The definition of the workspace is primarily driven by the robot’s structure, independently of the task.

Seja $q \in \mathcal{C}$, $\mathcal{W}$ é o espaço de trabalho que contém todos os vetores $x \in \mathcal{W}$ tal que, dava a geometria do robô, montando uma função:

$$ \text{fkine}: \mathcal{C} \rightarrow \mathcal{W}$$

O livro do Spong traz ainda os conceitos de _reachable workspace_ $\mathcal{W}_{reachable}$ (conjunto de pontos alcançáveis pelo manipulador) e _dexterous workspace_ $\mathcal{W}_{dexterous}$ (pontos que o manipulador alcança com orientação arbitrária). De forma que 
$$\mathcal{W}_{dexterous} \subseteq \mathcal{W}_{reachable}$$

que leva a descrição da configuração do robô para uma pose no espaço. Alguns exemplos a seguir:

![workspace](./media/workspace.png)

![scara](./media/scara_conf_space.png)

Para isso, precisamos formalizar nossa descrição do espaço. Próxima aula, começaremos o assunto **representação espacial** (ou movimento de corpos rígidos).