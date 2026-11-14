# Cinemática diferencial

A cinemática direta diz **onde** a ferramenta está. A cinemática diferencial diz **para onde
ela vai** quando cada junta se mexe um pouco — e é dela que saem velocidades, singularidades,
manipulabilidade e a cinemática inversa numérica.

🖥️ Versão interativa: [`aula.html`](./aula.html) (tecla `P` entra no modo apresentação).

## Motivação

Quase nada do que pedimos a um robô é "vá para esta pose":

- **Soldar, colar, pintar, fresar**: a ferramenta segue uma reta ou um cordão a velocidade
  constante.
- **Jog cartesiano** no _teach pendant_: o operador segura "+X" e espera uma linha reta.
- **Teleoperação e servo-visual**: um joystick ou uma câmera entregam "vá um pouco para lá",
  dezenas de vezes por segundo.

| | | |
|---|---|---|
| ![solda](./media/solda_fanuc.jpg) | ![teach pendant](./media/teach_pendant_abb.jpg) | ![canadarm2](./media/canadarm2.jpg) |
| Solda a arco. [Phasmatisnox, CC BY 3.0](https://commons.wikimedia.org/wiki/File:FANUC_6-axis_welding_robots.jpg) | _Teach pendant_. [Auledas, CC BY-SA 4.0](https://commons.wikimedia.org/wiki/File:Teach_Pendant_ABB.JPG) | Canadarm2. [NASA, domínio público](https://commons.wikimedia.org/wiki/File:STS-114_Steve_Robinson_on_Canadarm2.jpg) |

⚠️ A tarefa é dada como **velocidade da ferramenta**; os motores só entendem **velocidade de
junta**.

A inversa de posição não resolve sozinha: $x = f(q)$ é não linear e raramente é bijetora
(várias soluções, infinitas, ou nenhuma em forma fechada). Mas, numa configuração fixa, a
relação entre **velocidades** é linear:

$$\dot{x} = J(q)\,\dot{q}$$

| Pergunta | Operação |
|---|---|
| As juntas giram assim; como a ferramenta se move? | $\dot{x} = J\dot{q}$ |
| Em que configurações o robô "trava"? | posto de $J$ |
| Em que direções ele é ágil ou desajeitado? | valores singulares de $J$ |
| Quero esta velocidade na ferramenta; o que mando às juntas? | $\dot{q} = J^{-1}\dot{x}$, $J^{+}\dot{x}$ |
| Que torque segura esta força na ponta? | $\tau = J^\top F$ |

💡 O laço de [`rrr/rrr_jacobian.py`](../rrr/rrr_jacobian.py) e o `ikine_malha_fechada` do
pacote [`roarm_m2`](../roarm-m2) são a quarta linha da tabela.

## Derivando os espaços

A cinemática direta leva o espaço de configuração ($n$ juntas) ao espaço da tarefa
($m$ coordenadas), $f : \mathbb{R}^n \rightarrow \mathbb{R}^m$. Derivando no tempo:

$$\dot{x} = \frac{\partial f}{\partial q}\,\dot{q} = J(q)\,\dot{q}, \qquad J \in \mathbb{R}^{m \times n}$$

- **Coluna $i$**: velocidade da ferramenta quando só a junta $i$ gira a 1 rad/s.
- **Linha $k$**: quanto cada junta contribui para a coordenada $k$ da tarefa.
- $J$ depende de $q$: é linear nas velocidades, mas muda a cada configuração.

<details>
<summary>Dedução: por que "linear nas velocidades" (Taylor)</summary>

$$f(q + \Delta q) = f(q) + J(q)\,\Delta q + O(\lVert\Delta q\rVert^2)$$

Dividindo por $\Delta t$ e fazendo $\Delta t \rightarrow 0$ o termo quadrático some e sobra
$\dot{x} = J\dot{q}$, exata. Para passos finitos ele **não** some: é o motivo de a inversa
numérica precisar iterar.

</details>

# Jacobiana analítica

Escolha uma representação **mínima** da pose — posição $p$ e três ângulos $\phi$ — e derive:

$$x = \begin{bmatrix} p(q) \\ \phi(q) \end{bmatrix} \Rightarrow \dot{x} = \begin{bmatrix} \dot{p} \\ \dot{\phi} \end{bmatrix} = J_A(q)\,\dot{q}, \qquad J_A = \frac{\partial f}{\partial q}$$

- **Vantagem**: é só cálculo; serve direto para minimizar erro nas mesmas coordenadas.
- **Custo**: a parte de orientação fala em $\dot{\phi}$, não em velocidade angular, e herda as
  singularidades da representação.

## Braço 2R planar

$$x = a_1 c_1 + a_2 c_{12}, \qquad y = a_1 s_1 + a_2 s_{12}$$

$$J(q) = \begin{bmatrix} -a_1 s_1 - a_2 s_{12} & -a_2 s_{12} \\ a_1 c_1 + a_2 c_{12} & a_2 c_{12} \end{bmatrix}$$

<details>
<summary>Dedução: regra da cadeia, termo a termo</summary>

$$\dot{x} = \frac{\partial x}{\partial q_1}\dot{q}_1 + \frac{\partial x}{\partial q_2}\dot{q}_2$$

$$\frac{\partial x}{\partial q_1} = -a_1 s_1 - a_2 s_{12}, \quad \frac{\partial x}{\partial q_2} = -a_2 s_{12}, \quad \frac{\partial y}{\partial q_1} = a_1 c_1 + a_2 c_{12}, \quad \frac{\partial y}{\partial q_2} = a_2 c_{12}$$

A primeira coluna é $(-y, x)$: a posição da ponta girada de 90° — a junta 1 fazendo a ponta
girar em torno da base.

</details>

# Jacobiana geométrica

A saída agora é a velocidade **física** do efetuador, linear $v$ e angular $\omega$, na base:

$$\begin{bmatrix} v \\ \omega \end{bmatrix} = J(q)\,\dot{q} = \begin{bmatrix} J_v \\ J_\omega \end{bmatrix}\dot{q}, \qquad J \in \mathbb{R}^{6 \times n}$$

> Receita (DH padrão): com $z_{i-1}$ o eixo da junta $i$, $o_{i-1}$ a origem do referencial
> $i-1$ e $o_e$ a posição do efetuador, todos na base, a coluna $i$ é
>
> $$\text{rotativa: } \begin{bmatrix} z_{i-1} \times (o_e - o_{i-1}) \\ z_{i-1} \end{bmatrix} \qquad \text{prismática: } \begin{bmatrix} z_{i-1} \\ 0 \end{bmatrix}$$

![robô articulado](./media/robo_articulado.png)

_Figura: [EBatlleP, CC BY-SA 4.0](https://commons.wikimedia.org/wiki/File:Robot_articulat.svg)._

$z_{i-1}$ é a terceira coluna de $^0R_{i-1}$ e $o_{i-1}$ a quarta coluna de $^0T_{i-1}$: tudo
vem pronto da cinemática direta.

**Algoritmo.** Percorra a tabela DH acumulando $T \leftarrow T A_i$. _Antes_ de multiplicar
pela $A_i$ de uma junta, guarde $z = T_{[0:3,\,2]}$ e $o = T_{[0:3,\,3]}$. No fim,
$o_e = T_{[0:3,\,3]}$.

<details>
<summary>Dedução: parte linear, v = ω × r junta por junta</summary>

Congele todas as juntas menos a $i$. O que está depois dela vira um corpo rígido girando em
torno de $z_{i-1}$ com velocidade angular $\dot{q}_i z_{i-1}$:

$$v_{(i)} = \dot{q}_i\, z_{i-1} \times (o_e - o_{i-1})$$

Se a junta é prismática, o corpo translada: $v_{(i)} = \dot{q}_i z_{i-1}$, $\omega_{(i)} = 0$.
Velocidades de corpos rígidos encadeados se **somam**, e "soma de coluna vezes escalar" é
produto matriz-vetor.

</details>

<details>
<summary>Dedução: parte angular, via Ṙ Rᵀ</summary>

De $RR^\top = I$:

$$\dot{R}R^\top + R\dot{R}^\top = 0 \Rightarrow S = \dot{R}R^\top = -S^\top$$

$S$ é antissimétrica, com três números independentes, que **são** a velocidade angular:

$$S(\omega) = \begin{bmatrix} 0 & -\omega_z & \omega_y \\ \omega_z & 0 & -\omega_x \\ -\omega_y & \omega_x & 0 \end{bmatrix}, \qquad \dot{R} = S(\omega)R, \qquad S(\omega)r = \omega \times r$$

Para a cadeia $^0R_n = {}^0R_1 \cdots {}^{n-1}R_n$, derivar o produto e usar
$R\,S(\omega)\,R^\top = S(R\omega)$ dá

$$\omega_n = \sum_i \dot{q}_i\, z_{i-1} \quad \text{(juntas rotativas)}$$

É o que `jacobian_numerica` do pacote faz ao contrário: calcula $\dot{R}R^\top$ por diferenças
finitas e lê $\omega$ da parte antissimétrica.

</details>

## Analítica × geométrica

A velocidade angular **não** é a derivada de três ângulos:

$$\omega = T(\phi)\,\dot{\phi} \quad\Rightarrow\quad J = \begin{bmatrix} I & 0 \\ 0 & T(\phi) \end{bmatrix} J_A$$

| | Geométrica $J$ | Analítica $J_A$ |
|---|---|---|
| Saída | $(v, \omega)$ | $(\dot{p}, \dot{\phi})$ |
| Como obter | eixos e produtos vetoriais | derivadas parciais |
| Singularidades | só as do mecanismo | do mecanismo **+** da representação |
| Uso típico | velocidades, forças, manipulabilidade | erro de pose em coordenadas mínimas |

| | |
|---|---|
| ![sem gimbal lock](./media/sem_gimbal_lock.png) | ![gimbal lock](./media/gimbal_lock.png) |
| Três anéis independentes. [MathsPoetry, CC BY-SA 3.0](https://commons.wikimedia.org/wiki/File:No_gimbal_lock.png) | _Pitch_ de 90°: dois anéis no mesmo plano. [MathsPoetry, CC BY-SA 3.0](https://commons.wikimedia.org/wiki/File:Gimbal_lock.png) |

<details>
<summary>Dedução: T(φ) para roll-pitch-yaw (ZYX)</summary>

Com $R = R_z(\gamma) R_y(\beta) R_x(\alpha)$, cada taxa gira o corpo em torno do seu eixo, já
girado pelas rotações anteriores:

$$\omega = \dot{\gamma}\,z + \dot{\beta}\,R_z(\gamma)\,y + \dot{\alpha}\,R_z(\gamma)R_y(\beta)\,x$$

$$T(\phi) = \begin{bmatrix} c_\gamma c_\beta & -s_\gamma & 0 \\ s_\gamma c_\beta & c_\gamma & 0 \\ -s_\beta & 0 & 1 \end{bmatrix}, \quad \phi = (\alpha, \beta, \gamma), \quad \det T = \cos\beta$$

⚠️ Em $\beta = \pm 90°$ o determinante zera: é o _gimbal lock_ da [aula 03](../03-pose), visto
nas velocidades. É uma singularidade da **representação**, não do robô.

</details>

## Mudança de referencial

$v$ e $\omega$ são vetores livres; trocar o referencial em que estão escritos é girar os blocos:

$$^BJ = \begin{bmatrix} ^BR_A & 0 \\ 0 & ^BR_A \end{bmatrix} {}^AJ$$

- **Na base**: natural para trajetórias definidas no mundo.
- **No efetuador** ($^0R_e^\top$): natural para "avance 1 cm no eixo da ferramenta" e
  servo-visual com câmera na mão.

Se o **ponto** de interesse muda (ferramenta com deslocamento rígido $r$):

$$v_t = v_e + \omega \times r \quad\Rightarrow\quad J_t = \begin{bmatrix} I & -S(r) \\ 0 & I \end{bmatrix} J_e$$

💡 Mudar o referencial não altera posto, valores singulares nem singularidades.

# Exemplos para fazer à mão

## 1 · Braço 2R planar

$a_1 = a_2 = 1$ m, $q = (0, 90°)$. _(Lynch & Park, abertura do cap. 5, Fig. 5.1; Siciliano et al., § 3.3.)_

$$J = \begin{bmatrix} -1 & -1 \\ 1 & 0 \end{bmatrix}, \qquad \det J = 1 = a_1 a_2 \sin q_2$$

Para $v = (1, 0)$ m/s: $J^{-1} = \begin{bmatrix} 0 & 1 \\ -1 & -1 \end{bmatrix}$, logo
$\dot{q} = (0, -1)$ rad/s — só o cotovelo gira.

## 2 · Braço RRR planar

$a = (0{,}4;\ 0{,}3;\ 0{,}2)$ m (o robô de [`rrr/`](../rrr)), tarefa $(x, y, \phi)$.
_(Siciliano et al., § 3.2.1.)_

$$J = \begin{bmatrix} -a_1 s_1 - a_2 s_{12} - a_3 s_{123} & -a_2 s_{12} - a_3 s_{123} & -a_3 s_{123} \\ a_1 c_1 + a_2 c_{12} + a_3 c_{123} & a_2 c_{12} + a_3 c_{123} & a_3 c_{123} \\ 1 & 1 & 1 \end{bmatrix}$$

Em $q = (0, 90°, -90°)$:

$$J = \begin{bmatrix} -0{,}3 & -0{,}3 & 0 \\ 0{,}6 & 0{,}2 & 0{,}2 \\ 1 & 1 & 1 \end{bmatrix}, \qquad \det J = a_1 a_2 s_2 = 0{,}12$$

(Subtraia a coluna 2 da 1 e a 3 da 2: sobra o determinante do 2R. O terceiro elo não cria nem
remove singularidade.)

## 3 · SCARA (RRRP)

Três rotativas de eixo vertical e uma prismática vertical; ferramenta sobre o eixo da junta 3.
_(Spong, Hutchinson & Vidyasagar, 2ª ed., Exemplo 4.8, § 4.6.5 — lá a ordem das juntas é RRPR; aqui, a variante RRRP.)_

$$J = \begin{bmatrix} -a_1 s_1 - a_2 s_{12} & -a_2 s_{12} & 0 & 0 \\ a_1 c_1 + a_2 c_{12} & a_2 c_{12} & 0 & 0 \\ 0 & 0 & 0 & -1 \\ 0 & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 \\ 1 & 1 & 1 & 0 \end{bmatrix}$$

![SCARA](./media/scara_diagrama.png)

_Figura: [EBatlleP, CC BY-SA 4.0](https://commons.wikimedia.org/wiki/File:SCARA_manipulator_representation.svg)._

As linhas de $\omega_x$ e $\omega_y$ são nulas: o SCARA nunca inclina a ferramenta. Tirando-as
sobra uma 4×4 com $|\det| = a_1 a_2 |s_2|$.

## 4 · Braço antropomórfico (3R)

Base vertical, ombro e cotovelo horizontais paralelos. _(Siciliano et al., § 3.2.2 e § 3.3.)_
Com $r = a_2 c_2 + a_3 c_{23}$:

![braço antropomórfico](./media/antropomorfico.png)

_Figura: [EBatlleP, CC BY-SA 4.0](https://commons.wikimedia.org/wiki/File:Bra%C3%A7_robot_antropom%C3%B2rfic.svg)._

$$J_v = \begin{bmatrix} -s_1 r & -c_1(a_2 s_2 + a_3 s_{23}) & -a_3 c_1 s_{23} \\ c_1 r & -s_1(a_2 s_2 + a_3 s_{23}) & -a_3 s_1 s_{23} \\ 0 & r & a_3 c_{23} \end{bmatrix}$$

$$\det J_v = -a_2 a_3\, s_3\,(a_2 c_2 + a_3 c_{23})$$

Dois fatores, duas singularidades: **cotovelo** ($s_3 = 0$) e **ombro** ($r = 0$, ponta sobre o
eixo da base). É o molde do RoArm-M2-S.

# Singularidades

> Definição: $q$ é uma **singularidade cinemática** quando o posto de $J(q)$ é menor que o
> posto máximo. Para $J$ quadrada: $\det J(q) = 0$.

- **Uma direção some**: existe velocidade de ferramenta que nenhum $\dot{q}$ produz.
- **Velocidades de junta explodem**: perto dali, $J^{-1} \sim 1/\det$.
- **A inversa de posição degenera**: ramos se encontram, ou há infinitas soluções.

**De fronteira** (braço esticado ou dobrado, na borda do espaço de trabalho) ou **internas**
(eixos que se alinham, no meio do espaço de trabalho — as perigosas).

| Robô | det | Singular quando |
|---|---|---|
| 2R / RRR planar / SCARA | $a_1 a_2 s_2$ | cotovelo esticado ou dobrado |
| Antropomórfico | $-a_2 a_3 s_3 (a_2 c_2 + a_3 c_{23})$ | cotovelo **ou** ombro |
| Punho esférico | $-s_5$ | eixos 4 e 6 alinhados |

💡 Com punho esférico e o centro do punho como referência, $J$ fica triangular em blocos e as
singularidades de braço e de punho se procuram separadamente (Siciliano et al., § 3.3.1).

⚠️ Determinante só serve para matriz quadrada e não mede bem a proximidade. A ferramenta geral
são os **valores singulares**.

# Manipulabilidade

Com um "orçamento" $\lVert\dot{q}\rVert \leq 1$, as velocidades que a ferramenta alcança
formam um **elipsoide**:

$$v^\top (JJ^\top)^{-1} v \leq 1$$

Eixos: autovetores de $JJ^\top$. Semi-eixos: os valores singulares $\sigma_i$ de $J$.

$$w = \sqrt{\det(JJ^\top)} = \sigma_1\sigma_2\cdots\sigma_m \qquad \kappa = \frac{\sigma_{max}}{\sigma_{min}} \qquad \sigma_{min}$$

- $w$ (Yoshikawa, 1985): proporcional ao **volume** do elipsoide. Para $J$ quadrada, $w = |\det J|$.
- $\kappa$: a **forma** (1 = isotrópico).
- $\sigma_{min}$: velocidade garantida na pior direção — a distância até a singularidade.

<details>
<summary>Dedução: por que a imagem da esfera é um elipsoide</summary>

O $\dot{q}$ de menor norma que produz $v$ é $\dot{q} = J^\top(JJ^\top)^{-1}v$. Então

$$\dot{q}^\top\dot{q} = v^\top(JJ^\top)^{-1}JJ^\top(JJ^\top)^{-1}v = v^\top(JJ^\top)^{-1}v \leq 1$$

Com $J = U\Sigma V^\top$, $JJ^\top = U\Sigma^2U^\top$: nas coordenadas $U^\top v$ a condição é
$\sum (v_i/\sigma_i)^2 \leq 1$. E $\det(JJ^\top) = \prod\sigma_i^2$.

</details>

**Exemplo 5.** Para o 2R, $w = a_1 a_2 |s_2|$: máximo em $q_2 = \pm 90°$ e, com comprimento
total fixo, em $a_1 = a_2$ (Yoshikawa, 1985; Siciliano et al., § 3.9).

# Cinemática inversa pela jacobiana

Fora das singularidades, $\dot{q} = J^{-1}(q)\,\dot{x}$. Dois usos, a mesma conta.

## Inversa numérica: Newton-Raphson

$$q_{k+1} = q_k + J^{-1}(q_k)\,\big(x_d - f(q_k)\big)$$

<details>
<summary>Dedução a partir de Taylor</summary>

$$x_d = f(q_k + \Delta q) \approx f(q_k) + J(q_k)\Delta q \Rightarrow \Delta q = J^{-1}(q_k)\,e_k$$

Repete-se até $\lVert e\rVert$ ficar abaixo da tolerância; perto da solução a convergência é
quadrática. O **chute inicial** decide o ramo (cotovelo para cima ou para baixo); longe da
solução o passo pode ser absurdo (daí o `passo_maximo` de `control.py`).

</details>

**Exemplo 6.** 2R com $a_1 = a_2 = 1$ m, $x_d = (0{,}366;\ 1{,}366)$, $q_0 = (0, 60°)$
_(mesmo alvo do Exemplo 6.1 de Lynch & Park, § 6.2.2; lá o chute é $(0, 30°)$ e o erro inclui orientação)_:

$$f(q_0) = (1{,}500;\ 0{,}866), \quad e_0 = (-1{,}134;\ 0{,}500), \quad J(q_0) = \begin{bmatrix} -0{,}866 & -0{,}866 \\ 1{,}500 & 0{,}500 \end{bmatrix}, \quad J^{-1} = \begin{bmatrix} 0{,}577 & 1 \\ -1{,}732 & -1 \end{bmatrix}$$

$\Delta q = (-8{,}9°;\ 83{,}9°)$, logo $q_1 = (-8{,}9°;\ 143{,}9°)$. Em seguida:
$(41{,}2°; 97{,}9°) \rightarrow (27{,}1°; 93{,}9°) \rightarrow (30{,}0°; 90{,}1°)$, com erros
$0{,}82 \rightarrow 0{,}37 \rightarrow 0{,}055 \rightarrow 0{,}0013$ m.

## Movimento linear (_resolved-rate_)

Quero a ponta sobre a reta $x_d(t) = x_0 + s(t)(x_1 - x_0)$. A cada $\Delta t$:

$$\dot{q} = J^{-1}(q)\,\big(\dot{x}_d + K e\big), \qquad e = x_d - f(q)$$

<details>
<summary>Dedução: por que somar K e</summary>

Integrar $\dot{q} = J^{-1}\dot{x}_d$ com passo finito acumula o erro de linearização: a ponta
**deriva**. Realimentando, e usando $\dot{x} = J\dot{q}$:

$$\dot{e} = \dot{x}_d - JJ^{-1}(\dot{x}_d + Ke) \Rightarrow \dot{e} + Ke = 0$$

O erro decai exponencialmente. Em tempo discreto, $K\Delta t < 2$ para estabilidade. Com
$\dot{x}_d = 0$ e $K\Delta t = 1$ recupera-se o Newton-Raphson.

</details>

💡 **MoveJ × MoveL**: MoveJ interpola no espaço de configuração (rápido, sem singularidade,
ponta em arco); MoveL interpola no espaço da tarefa e usa a jacobiana (ponta em reta, sujeito
a singularidades no caminho).

_Referências: Whitney (1969); Corke, cap. 8; Siciliano et al., § 3.7._

# Pseudo-inversa e SVD

| Caso | Sistema $J\dot{q} = \dot{x}$ | $J^+$ | O que escolhe |
|---|---|---|---|
| $m < n$ · redundante | infinitas soluções | $J^\top(JJ^\top)^{-1}$ | menor $\lVert\dot{q}\rVert$ |
| $m = n$ · posto cheio | única | $J^{-1}$ | — |
| $m > n$ · subatuado | em geral nenhuma | $(J^\top J)^{-1}J^\top$ | menor $\lVert J\dot{q} - \dot{x}\rVert$ |

<details>
<summary>Dedução: norma mínima por multiplicadores de Lagrange</summary>

Minimizar $\tfrac12\dot{q}^\top\dot{q}$ sujeito a $J\dot{q} = \dot{x}$:

$$L = \tfrac12\dot{q}^\top\dot{q} + \lambda^\top(\dot{x} - J\dot{q}) \Rightarrow \dot{q} = J^\top\lambda \Rightarrow JJ^\top\lambda = \dot{x} \Rightarrow \dot{q} = J^\top(JJ^\top)^{-1}\dot{x}$$

</details>

**Espaço nulo** (redundância): move as juntas sem mover a ferramenta.

$$\dot{q} = J^+\dot{x} + (I - J^+J)\,\dot{q}_0$$

## A anatomia: SVD

$$J = U\Sigma V^\top = \sum_i \sigma_i\, u_i v_i^\top$$

![SVD](./media/svd.png)

_Girar ($V^\top$), esticar ($\Sigma$), girar ($U$); $M$ é a nossa $J$. Figura: [Georg-Johann, CC BY-SA 3.0](https://commons.wikimedia.org/wiki/File:Singular-Value-Decomposition.svg)._

- $v_i$ (colunas de $V$): direções ortonormais no espaço das juntas.
- $u_i$ (colunas de $U$): direções ortonormais no espaço da tarefa — os eixos do elipsoide.
- $\sigma_i$: o ganho de cada par.

| Conceito | Lido na SVD |
|---|---|
| posto de $J$ | nº de $\sigma_i > 0$ |
| singularidade | $\sigma_{min} = 0$, direção perdida $= u_{min}$ |
| manipulabilidade | $\prod\sigma_i$ |
| número de condição | $\sigma_{max}/\sigma_{min}$ |
| espaço nulo | $v_i$ com $\sigma_i = 0$, ou sem par |

## Inverter pela SVD — e por que explode

$$J^+ = V\Sigma^+U^\top = \sum_i \frac{1}{\sigma_i}\, v_i u_i^\top$$

Perto da singularidade $\sigma_{min} \rightarrow 0$ e a divisão explode, exatamente na direção
$u_{min}$.

> Mínimos quadrados amortecidos (DLS):
>
> $$J^* = J^\top(JJ^\top + \lambda^2 I)^{-1} = \sum_i \frac{\sigma_i}{\sigma_i^2 + \lambda^2}\, v_i u_i^\top$$

Longe ($\sigma \gg \lambda$) o ganho é $\approx 1/\sigma$; perto ($\sigma \ll \lambda$) vai a
zero, com máximo $1/(2\lambda)$ em $\sigma = \lambda$. Troca precisão de trajetória por
velocidades de junta limitadas. É a `pinv_amortecida` de `roarm_m2/control.py`.
_(Nakamura & Hanafusa, 1986; Wampler, 1986; Siciliano et al., § 3.5.2.)_

<details>
<summary>Dedução: DLS como mínimos quadrados regularizados</summary>

$$\min\ \lVert J\dot{q} - \dot{x}\rVert^2 + \lambda^2\lVert\dot{q}\rVert^2 \Rightarrow (J^\top J + \lambda^2 I)\dot{q} = J^\top\dot{x}$$

e $(J^\top J + \lambda^2 I)^{-1}J^\top = J^\top(JJ^\top + \lambda^2 I)^{-1}$. Com a SVD,
$JJ^\top + \lambda^2 I = U(\Sigma^2 + \lambda^2 I)U^\top$, de onde sai a forma em $\sigma_i$.
A alternativa truncada (ganho $1/\sigma$ acima de um limiar, zero abaixo) é descontínua.

</details>

**Exemplo 7.** $J$ do exemplo 1: $JJ^\top = \begin{bmatrix} 2 & -1 \\ -1 & 1 \end{bmatrix}$,
autovalores $(3 \pm \sqrt5)/2$, logo $\sigma_1 = 1{,}618$, $\sigma_2 = 0{,}618$, $w = 1$,
$\kappa = 2{,}618$.

**Exemplo 8.** RRR em $q = (0, 90°, -90°)$ só com posição,
$J_v = \begin{bmatrix} -0{,}3 & -0{,}3 & 0 \\ 0{,}6 & 0{,}2 & 0{,}2 \end{bmatrix}$, $v = (0{,}1;\ 0)$:
$JJ^\top = \begin{bmatrix} 0{,}18 & -0{,}24 \\ -0{,}24 & 0{,}44 \end{bmatrix}$, $\det = 0{,}0216$,
$\dot{q} = J^\top(JJ^\top)^{-1}v = (0{,}056;\ -0{,}389;\ 0{,}222)$ rad/s.

# No RoArm-M2-S

Tabela DH do pacote [`roarm_m2`](../roarm-m2) (metros e radianos):

| linha | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ | |
|---|---|---|---|---|---|
| 1 | $q_1$ | 0,12606 | 0 | $-\pi/2$ | base |
| 2 | $q_2 - \pi/2$ | 0 | 0,23682 | 0 | ombro |
| v1 | $\pi/2$ | 0 | 0,03 | 0 | **fixa** (degrau do cotovelo) |
| 3 | $q_3$ | 0 | 0,215 | $+\pi/2$ | cotovelo |
| 4 | $q_4$ | 0 | 0,06515 | 0 | punho / garra |

**Roteiro para preencher `jacobian()`**

1. `A = self.transformacoes(q)` devolve as cinco $A_i$ na ordem.
2. Acumule $T$; antes de multiplicar por uma linha rotativa, guarde `z = T[:3, 2]` e `o = T[:3, 3]`.
3. A linha `v1` entra no acúmulo, mas **não** gera coluna.
4. Coluna $i$: `np.cross(z, o_e - o)` em cima, `z` embaixo. Resultado 6×4.
5. Confira com `jacobian_numerica(q)` e com `pytest testes -q`.

Conferência no _home_ ($q = 0$): $\sigma(J_v) = (0{,}458;\ 0{,}317;\ 0{,}145)$, $w = 0{,}0210$.

## Onde ele é singular

As três primeiras juntas são um braço antropomórfico. Os elos 2 e `v1` formam um "L" rígido,
equivalente a um elo $a_2' = \mathrm{hypot}(0{,}23682;\ 0{,}03) = 0{,}2387$ m girado de
$\gamma = \mathrm{atan2}(0{,}03;\ 0{,}23682) = 0{,}126$ rad. Com $q_4 = 0$, $L = 0{,}280$ m.

| Singularidade | Condição | Dentro dos limites? | O que $q_4$ faz |
|---|---|---|---|
| Cotovelo esticado | $q_3 = \gamma - \pi/2 \approx -82{,}8°$ | sim | com $q_4 = 0$, $\sigma_{min} = 0$; com $q_4 \neq 0$ devolve um pouco de posto |
| Cotovelo dobrado | $q_3 = \gamma + \pi/2$ | não | — |
| Ombro | ponta sobre $z_0$ | sim | salva: $\sigma_{min} = a_4 \approx 0{,}065$ em vez de 0 |

⚠️ Para a tarefa de posição ($J_v$, 3×4) o braço é redundante, e é a quarta junta que evita a
singularidade de ombro. Se $q_4$ estiver ocupado com a garra, sobra um 3R e as duas
singularidades voltam inteiras.

## Medir e checar

Funciona com a jacobiana numérica; troque por `k.jacobian` quando a sua estiver pronta.

```python
# diferencial.py - manipulabilidade e checagem de singularidade
import numpy as np
from roarm_m2 import RoArmM2Kinematics, model

k = RoArmM2Kinematics()
POSICAO = slice(0, 3)                 # linhas de v em J (6x4)

def jv(q, J_de=None):
    """Parte linear da jacobiana, 3x4."""
    J_de = J_de or k.jacobian_numerica
    return np.asarray(J_de(q))[POSICAO, :]

def medidas(q, J_de=None):
    """Valores singulares, manipulabilidade de Yoshikawa e n. de condicao."""
    s = np.linalg.svd(jv(q, J_de), compute_uv=False)   # s[0] >= s[1] >= s[2]
    w = float(np.prod(s))                               # = sqrt(det(J J^T))
    cond = float(s[0] / s[-1]) if s[-1] > 1e-12 else np.inf
    return s, w, cond

def checa_singularidade(q, alerta=0.03, critico=0.01, J_de=None):
    """Classifica a configuracao pelo MENOR valor singular (m/rad).

    Devolve (estado, sigma_min, direcao_perdida), em que direcao_perdida e o
    vetor u_min: a direcao da ferramenta que esta ficando cara.
    """
    U, s, _ = np.linalg.svd(jv(q, J_de))
    estado = "singular" if s[-1] < critico else "perto" if s[-1] < alerta else "regular"
    return estado, float(s[-1]), U[:, -1]

if __name__ == "__main__":
    g = k.gamma
    casos = {
        "home":              [0.0, 0.0, 0.0, 0.0],
        "cotovelo esticado": [0.2, 0.3, g - np.pi / 2, 0.0],
        "idem, q4 = -0.5":   [0.2, 0.3, g - np.pi / 2, -0.5],
        "ponta sobre z0":    [0.4, -0.8, -0.2101, 0.0],
    }
    for nome, q in casos.items():
        s, w, cond = medidas(q)
        estado, smin, u = checa_singularidade(q)
        print(f"{nome:18s} sigma={np.round(s, 4)} w={w:.5f} cond={cond:8.1f} "
              f"-> {estado:8s} u_min={np.round(u, 2)}")
```

## Pseudo-inversa pela SVD e movimento linear com guarda

```python
# movimento_linear.py - reta no espaco da tarefa com checagem de singularidade
import numpy as np
from roarm_m2 import RoArmM2, model, pinv_amortecida

def pinv_svd(J, lam=0.0):
    """J* = V diag(s / (s^2 + lam^2)) U^T.  lam = 0 e a pseudo-inversa pura."""
    U, s, Vt = np.linalg.svd(J, full_matrices=False)
    ganho = s / (s**2 + lam**2) if lam > 0 else np.where(s > 1e-9, 1.0 / s, 0.0)
    return Vt.T @ np.diag(ganho) @ U.T

def lambda_adaptativo(sigma_min, alerta=0.03, lam_max=0.05):
    """Zero longe da singularidade, cresce suave ate lam_max dentro da zona de alerta."""
    if sigma_min >= alerta:
        return 0.0
    return lam_max * np.sqrt(1.0 - (sigma_min / alerta) ** 2)

def mover_linear(robo, p_fim, passos=60, kdt=0.5, dt=0.05,
                 alerta=0.03, critico=0.008, J_de=None, verboso=True):
    """Leva a ponta em linha reta ate p_fim (m). Para se a singularidade for critica."""
    J_de = J_de or robo.jacobian_numerica
    q = robo.q_atual()
    p_ini = robo.fkine(q)[:3, 3]
    p_fim = np.asarray(p_fim, float)
    for i in range(1, passos + 1):
        p_d = p_ini + (p_fim - p_ini) * i / passos          # ponto da reta
        e = p_d - robo.fkine(q)[:3, 3]                       # inclui o avanco + a correcao
        J = np.asarray(J_de(q))[:3, :]
        smin = np.linalg.svd(J, compute_uv=False)[-1]
        if smin < critico:
            print(f"[parado] passo {i}: sigma_min = {smin:.4f} - singularidade no caminho")
            return False
        lam = lambda_adaptativo(smin, alerta)
        dq = pinv_svd(J, lam) @ (kdt * e + (p_fim - p_ini) / passos * (1 - kdt))
        q_cmd = model.h_inv(model.saturar(model.h(q + dq), robo.limites))
        robo.mover(q_cmd, saturar=True)
        if dt:
            import time; time.sleep(dt)
        q = robo.q_atual()
        if verboso:
            print(f"{i:3d}  |e|={np.linalg.norm(e):.4f}  sigma_min={smin:.4f}  lam={lam:.3f}")
    return True

if __name__ == "__main__":
    J = np.random.default_rng(0).normal(size=(3, 4))
    assert np.allclose(pinv_svd(J), np.linalg.pinv(J))                   # pura
    assert np.allclose(pinv_svd(J, 0.01), pinv_amortecida(J, 0.01))      # = control.py

    with RoArmM2.simulado() as robo:        # troque por RoArmM2("/dev/tty.usbserial-10")
        robo.home()
        ok = mover_linear(robo, [0.20, 0.10, 0.30], dt=0.0)
        print("chegou" if ok else "abortou", np.round(robo.fkine(robo.q_atual())[:3, 3], 4))
```

## Atividade de código

1. Implemente `jacobian()` (em `exemplos/05_minha_cinematica.py` ou direto no pacote) e faça
   `test_jacobiana_analitica_bate_com_a_numerica` passar.
2. Rode `diferencial.py` com a sua jacobiana e compare com a numérica.
3. Faça uma varredura de $w$ no plano $(q_2, q_3)$ e reproduza o mapa da demo.
4. Com `mover_linear`, mande a ponta do _home_ para $(0{,}49;\ 0;\ 0{,}30)$ e depois para
   $(0{,}53;\ 0;\ 0{,}20)$. Explique o que acontece em cada caso.

# Ponte para a estática

$$\tau = J^\top(q)\,F$$

Trabalho virtual: $\tau^\top\dot{q} = F^\top v = F^\top J\dot{q}$ para todo $\dot{q}$.

- **Dualidade**: o elipsoide de força é $F^\top(JJ^\top)F \leq 1$ — mesmos eixos, semi-eixos
  $1/\sigma_i$. Onde o robô é rápido, é fraco.
- **Na singularidade** há uma direção em que o robô sustenta força com torque zero.
- **Jacobiana transposta** como inversa barata: $\dot{q} = KJ^\top e$ (Siciliano et al., § 3.7.2).

# Síntese

| Conceito | Fórmula | Para quê |
|---|---|---|
| Cinemática diferencial | $\dot{x} = J(q)\dot{q}$ | juntas → ferramenta |
| Coluna geométrica | $[z \times (o_e - o);\ z]$ | montar $J$ sem derivar |
| Analítica ↔ geométrica | $J = \mathrm{blkdiag}(I, T(\phi))\,J_A$ | trocar $\dot\phi$ por $\omega$ |
| Singularidade | posto cai · $\sigma_{min} = 0$ | onde não ir |
| Manipulabilidade | $w = \sqrt{\det(JJ^\top)} = \prod\sigma_i$ | distância da singularidade |
| Inversa numérica / MoveL | $\dot{q} = J^{-1}(\dot{x}_d + Ke)$ | ferramenta → juntas |
| Pseudo-inversa | $J^+ = V\Sigma^+U^\top$ | $J$ não quadrada; norma mínima |
| Amortecida (DLS) | $\sigma/(\sigma^2 + \lambda^2)$ | atravessar perto de singularidade |
| Estática | $\tau = J^\top F$ | força → torque |

## Referências

- Lynch, K. M.; Park, F. C. _Modern Robotics_. Cambridge, 2017. Cap. 5 (§ 5.3 singularidades, § 5.4 manipulabilidade) e § 6.2–6.3 (Exemplo 6.1).
- Siciliano, B. et al. _Robotics: Modelling, Planning and Control_. Springer, 2009. Cap. 3
  (§ 3.1 geométrica, § 3.2 estruturas típicas, § 3.3 singularidades, § 3.5 inversa diferencial,
  § 3.6 analítica, § 3.7 algoritmos de inversa, § 3.8 estática, § 3.9 manipulabilidade).
- Corke, P. _Robotics, Vision and Control_, 3ª ed. Springer, 2023. Cap. 8 (relações de velocidade).
- Spong, M. W.; Hutchinson, S.; Vidyasagar, M. _Robot Modeling and Control_, 2ª ed. Wiley, 2020. Cap. 4 (Exemplo 4.8, § 4.9, § 4.12).
- Yoshikawa, T. "Manipulability of Robotic Mechanisms". _Int. J. Robotics Research_ 4(2), 1985.
- Whitney, D. E. "Resolved Motion Rate Control of Manipulators and Human Prostheses".
  _IEEE Trans. Man-Machine Systems_ 10(2), 1969.
- Nakamura, Y.; Hanafusa, H. "Inverse Kinematic Solutions with Singularity Robustness for Robot
  Manipulator Control". _ASME J. Dyn. Syst., Meas., Control_ 108, 1986.
- Wampler, C. W. "Manipulator Inverse Kinematic Solutions Based on Vector Formulations and
  Damped Least-Squares Methods". _IEEE Trans. SMC_ 16(1), 1986.
