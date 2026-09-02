# Representação de pose

Como descrever, matematicamente, **onde** um corpo está e **para onde** ele aponta?
Na aula anterior chegamos ao espaço de configuração; agora precisamos das ferramentas para
falar de posição **e** orientação de forma precisa: a **pose**.

![referenciais reais](./media/poses_real.png)

Cada objeto de interesse carrega um **referencial** (_coordinate frame_): o chão $\{0\}$, a base
móvel $\{M\}$, a base do braço $\{B\}$, o efetuador $\{E\}$, o objeto $\{P\}$ e a câmera $\{C\}$.
Toda a aula é sobre como relacionar esses referenciais.

## Pose é relativa

Não existe "a pose" de um objeto: existe a pose de um referencial **em relação a outro**.
Denotamos por
$$^A\xi_B$$
a pose do referencial $\{B\}$ expressa no referencial $\{A\}$.

- Dois movimentos rígidos diferentes levam $\{A\}$ a lugares diferentes.
- O **mesmo** movimento rígido aplicado a pontos de partida diferentes chega a lugares diferentes.

💡 Só faz sentido perguntar "qual a pose?" depois de fixar o referencial de referência.

🔗 [Visualizador 3D online](https://3dviewer.net/#model=https://github.com/petercorke/RVC3-python/blob/main/figures/3d/fig2_4.gltf)

![qr code do visualizador](./media/qr_code_pose.png)

# Grupos de Lie

Rotações e movimentos de corpo rígido em duas e três dimensões podem ser representados por
matrizes com uma **estrutura** especial. Essa estrutura é a de um **grupo de Lie**.

> Definição: Um grupo de Lie é um **grupo** que também é uma **variedade diferenciável**.

## Grupo algébrico

> Definição: Estrutura matemática formada por elementos e um único operador. Um grupo
> $\mathbf{G}$ tem as seguintes propriedades:
> 1. **Fechamento**: se $g_1, g_2 \in \mathbf{G}$, então $g_1 \diamond g_2 \in \mathbf{G}$. Em geral, grupos não são comutativos, então $g_1 \diamond g_2 \neq g_2 \diamond g_1$.
> 2. **Associatividade**: $(g_1 \diamond g_2) \diamond g_3 = g_1 \diamond (g_2 \diamond g_3)$.
> 3. **Identidade**: existe $I \in \mathbf{G}$ tal que, para todo $g \in \mathbf{G}$, $g \diamond I = I \diamond g = g$.
> 4. **Inversa**: para todo $g \in \mathbf{G}$ existe uma única inversa $h \in \mathbf{G}$ tal que $g \diamond h = h \diamond g = I$.

## Variedade diferenciável

> Definição: Uma variedade (_manifold_) é uma estrutura topológica que, perto de cada ponto, se
> parece localmente com o espaço euclidiano. Uma variedade diferenciável tem estrutura suave: em
> qualquer ponto da variedade podemos construir vetores tangentes.

⚠️ É por isso que $SO(3)$ **não** é $\mathbb{R}^3$: localmente parece, globalmente não.

## O grupo de Lie do movimento rígido

Os grupos que nos interessam são $SE(3)$ no espaço e $SE(2)$ para movimento planar:
$$^X\xi_Y \in SE(3)$$

Escrevendo o operador do grupo como $\oplus$:
$$^A\xi_C = ^A\xi_B \oplus ^B\xi_C$$
$$^B\xi_A = \ominus ^A\xi_B$$
$$^A\xi_A = \varnothing, \quad ^A\xi_B \ominus ^A\xi_B = \ominus ^A\xi_B \oplus ^A\xi_B = \varnothing$$
$$^A\xi_B \oplus \varnothing = \varnothing \oplus ^A\xi_B = ^A\xi_B$$

E a ação sobre um ponto:
$$^A P = ^A\xi_B \cdot ^B P$$

## Grafo de poses (_pose graph_)

Montamos um grafo em que os nós são referenciais e as arestas são poses relativas conhecidas.

Para o cenário do laboratório:
$$^0\xi_M \oplus ^M\xi_B \oplus ^B\xi_E \oplus ^E\xi_P = ^0\xi_C \oplus ^C\xi_P$$

Suponha que queremos $^E\xi_P$ (a pose do objeto vista pelo efetuador), que é desconhecida.
Basta isolar, usando as propriedades do grupo:
$$^E\xi_P = \ominus ^B\xi_E \ominus ^M\xi_B \ominus ^0\xi_M \oplus ^0\xi_C \oplus ^C\xi_P$$

💡 Note que a ordem importa: como o grupo não é comutativo, os $\ominus$ aparecem na ordem
inversa do caminho percorrido.

# Rotação

## Rotação no plano

![rotação 2d](./media/rotation_2d.png)

Escrevendo os versores de $\{B\}$ nas coordenadas de $\{A\}$, cada coluna da matriz é a imagem de
um versor:
$$^A_B R = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}$$

## Matrizes de rotação em 3D

$$R_x(\theta) = \begin{bmatrix}1 & 0 & 0 \\ 0 & \cos\theta & -\sin\theta \\ 0 & \sin\theta & \cos\theta\end{bmatrix}$$

$$R_y(\theta) = \begin{bmatrix} \cos\theta & 0 & \sin\theta \\ 0 & 1 & 0 \\ -\sin\theta & 0 & \cos\theta\end{bmatrix}$$

$$R_z(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta & 0 \\ \sin\theta & \cos\theta & 0 \\ 0 & 0 & 1\end{bmatrix}$$

## Rotação não é comutativa

![não comutativa](./media/non-commutative.png)

Aplicar $R_x(\pi/2)$ e depois $R_y(\pi/2)$ **não** dá o mesmo resultado que a ordem inversa.

## A matriz de rotação é membro do grupo ortogonal especial

$$R \in SO(n) \subset \mathbb{R}^{n \times n}$$

Vendo $\xi$ como uma matriz de $SO(n)$ (caso de rotação pura), a implementação das operações é:

| Operação | Símbolo | Implementação |
|---|---|---|
| composição | $\xi_1 \oplus \xi_2$ | $R_1 R_2$ (produto de matrizes) |
| inversa | $\ominus \xi$ | $R^{-1} = R^\top$ (transposta) |
| identidade | $\varnothing$ | $I_n$ |
| transformação de vetor | $\xi \cdot v$ | $R v$ |

Propriedades: $R^\top R = I$ e $\det(R) = +1$.

## Representação por três ângulos

> Teorema da rotação de Euler: Quaisquer dois referenciais ortonormais independentes podem ser
> relacionados por uma sequência de rotações (não mais que três) em torno de eixos coordenados,
> em que duas rotações sucessivas não podem ser em torno do mesmo eixo.

Isso dá **12** sequências possíveis:

| | | |
|---|---|---|
| XYX | ZXZ | YZX |
| XZX | ZYZ | YXZ |
| YXY | XYZ | ZXY |
| YZY | XZY | ZYX |

### Ângulos de Euler

O termo é ambíguo: normalmente é uma convenção implícita de cada área.

- Dinâmica mecânica: **ZYZ** $$R(\phi, \theta, \psi) = R_z(\phi) R_y(\theta) R_z(\psi)$$
- _Roll-pitch-yaw_: **ZYX (móveis)** ou XYZ (manipuladores) $$R(\alpha, \beta, \gamma) = R_z(\gamma) R_y(\beta) R_x(\alpha)$$

### Roll-pitch-yaw expandido

$$R(\alpha, \beta,\gamma) = R_z(\gamma) R_y(\beta) R_x(\alpha)$$

$$= \begin{bmatrix} c_\gamma & -s_\gamma & 0 \\ s_\gamma & c_\gamma & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} c_\beta & 0 & s_\beta \\ 0 & 1 & 0 \\ -s_\beta & 0 & c_\beta \end{bmatrix} \begin{bmatrix} 1 & 0 & 0 \\ 0 & c_\alpha & -s_\alpha \\ 0 & s_\alpha & c_\alpha \end{bmatrix}$$

$$= \begin{bmatrix} c_\gamma c_\beta & -s_\gamma c_\alpha + c_\gamma s_\beta s_\alpha & s_\gamma s_\alpha + c_\gamma s_\beta c_\alpha \\ s_\gamma c_\beta & c_\gamma c_\alpha + s_\gamma s_\beta s_\alpha & -c_\gamma s_\alpha + s_\gamma s_\beta c_\alpha \\ -s_\beta & c_\beta s_\alpha & c_\beta c_\alpha \end{bmatrix}$$

⚠️ Toda representação por três ângulos tem **singularidade** (_gimbal lock_): em
$\beta = \pm 90°$ perdemos um grau de liberdade e $\alpha$ e $\gamma$ passam a fazer a mesma coisa.

## Rotação ângulo-eixo

![ângulo-eixo](./media/angle_axis.png)

A ideia é levar o eixo $k$ para $z$, girar $\theta$ e voltar:
$$R_{k,\theta} = ^0_1R \, R_{z,\theta} \, ^0_1R^{-1} = R_{z,\alpha} R_{y,\beta} R_{z,\theta} R_{y,-\beta} R_{z,-\alpha}$$

Expandindo (fórmula de Rodrigues):
$$R_{k, \theta} = \begin{bmatrix}k_x^2(1 - c_\theta) + c_\theta & k_x k_y (1 - c_\theta) - k_z s_\theta & k_x k_z (1 - c_\theta) + k_y s_\theta \\ k_x k_y (1 - c_\theta) + k_z s_\theta & k_y^2 (1 - c_\theta) + c_\theta & k_y k_z (1 - c_\theta) - k_x s_\theta \\ k_x k_z (1 - c_\theta) - k_y s_\theta & k_y k_z(1 - c_\theta ) + k_x s_\theta & k_z^2 (1 - c_\theta) + c_\theta\end{bmatrix}$$

> ⚠️ A representação eixo-ângulo não é única: $(k, \theta)  \equiv  (−k, 360° − \theta)  ≡  (k, \theta − 360°)$
> Como recuperar o sinal: O sinal de $\sin(\theta)$ está na parte antissimétrica de $R$, que é o único lugar onde a orientação sobrevive:
> $w = \begin{bmatrix}R_{3,2} - R_{2,3} \\ R_{1,3} - R_{3,1} \\ R_{2,1} - R_{1,2}\end{bmatrix}  = 2 \sin(\theta) \cdot k$


### Autovalores da matriz de rotação

Da definição de autovalores e autovetores:
$$R v = \lambda v$$

Como $R$ é quadrada e $\det(R) = 1 \neq 0$, sempre temos 3 autovalores. Em particular, sempre
existe $\lambda = 1$, e nesse caso:
$$R v = v$$

Ou seja, esse vetor **não muda** quando aplicamos a rotação: $v$ está no **eixo de rotação**.

## $\xi$ como quatérnio unitário

$$\hat{q} \in S^3 \rightarrow SO(3) \subset \mathbb{R}^{3\times 3}$$

| Operação | Implementação |
|---|---|
| composição | $\hat{q}_1 \cdot \hat{q}_2$ (produto de quatérnios) |
| inversa | $\hat{q}^*$ (conjugado) |
| identidade | $1$ |
| transformação de vetor | $\hat{q} \cdot \tilde{v} \cdot \hat{q}^*$, com $\tilde{v} = 0\ \langle v \rangle$ um quatérnio puro |

Não é comutativo: $\hat{q}_1 \hat{q}_2 \neq \hat{q}_2 \hat{q}_1$.

**Importante:** $(\hat{q}_1 \hat{q}_2)^* = \hat{q}_2^* \hat{q}_1^*$

### Meio ângulo em torno do eixo

O quatérnio unitário é o par (eixo, ângulo) do ângulo-eixo, com o ângulo **pela metade**:

$$\hat{q} = \cos\frac{\theta}{2} + \hat{n}\sin\frac{\theta}{2} = \left(\cos\frac{\theta}{2},\ \hat{n}\sin\frac{\theta}{2}\right)$$

em que $\hat{n} = n_x\mathbf{i} + n_y\mathbf{j} + n_z\mathbf{k}$ é o eixo unitário. A parte escalar
$w = \cos(\theta/2)$ diz **quanto** se gira; a parte vetorial diz **em torno de quê**.

- **Norma unitária de graça**: $\cos^2(\theta/2) + \sin^2(\theta/2)\|\hat{n}\|^2 = 1$. Por isso
  $\hat{q} \in S^3$, e renormalizar é só dividir pela norma.
- $\theta = 0 \Rightarrow \hat{q} = 1$ (identidade). E $\theta = 360° \Rightarrow \hat{q} = -1$:
  o corpo voltou ao lugar, mas o quatérnio trocou de sinal. São precisos **720°** para $\hat{q}$
  voltar ao valor original — o mapeamento duplo visto de outro ângulo.
- **Por que a metade**: o vetor é girado pelo sanduíche $\hat{q}\tilde{v}\hat{q}^*$, e cada um dos
  dois fatores contribui com $\theta/2$.

💡 Material suplementar: [vídeo do 3Blue1Brown sobre quatérnios e rotação em 3D](https://www.youtube.com/watch?v=d4EgbgTm0Bg).

# Pose em três dimensões

![pose 3d](./media/handwrite_pose.png)

Temos $^BP$, mas queremos $^AP$.

## Preliminar: vetores homogêneos

Temos o operador $\tilde{(\cdot)}: \mathbb{R}^3 \rightarrow \mathbb{P}^3$
$$^A P = \begin{bmatrix} ^A x \\ ^A y \\ ^A z \end{bmatrix} \in \mathbb{R}^3 \rightarrow \ ^A \tilde{P} = \begin{bmatrix} ^A x \\ ^A y \\ ^A z \\ 1 \end{bmatrix} \in \mathbb{P}^3 \subset \mathbb{R}^4$$

E o operador inverso $\epsilon(\cdot): \mathbb{P}^3 \rightarrow \mathbb{R}^3$, tal que
$\epsilon(^A\tilde{P}) = \ ^AP$.

## Matriz de transformação homogênea

$$\begin{bmatrix} ^A x \\ ^A y \\ ^A z \\ 1 \end{bmatrix} = \begin{bmatrix} ^A_B R & ^A P_{BORG} \\ 0_{1 \times 3} & 1 \end{bmatrix} \begin{bmatrix} ^B x \\ ^B y \\ ^B z \\ 1 \end{bmatrix}$$

$$^A \tilde{P} = \ ^A_B T \ ^B \tilde{P}$$

### $\xi$ como matriz de $SE(3)$

$$T \in SE(3) \subset \mathbb{R}^{4 \times 4}$$

| Operação | Implementação |
|---|---|
| composição | $T_1 T_2$ |
| inversa | $T^{-1} \neq T^\top$ |
| identidade | $I_4$ |
| transformação de vetor | $T \tilde{v}$ |

⚠️ Diferente de $SO(3)$: aqui a transposta **não** é a inversa. A inversa tem forma fechada:
$$T^{-1} = \begin{bmatrix} R^\top & -R^\top p \\ 0 & 1\end{bmatrix}$$

## $\xi$ como par vetor-quatérnio

$$(t, \hat{q}) \in \mathbb{R}^3 \times S^3 \rightarrow SE(3)$$

| Operação | Implementação |
|---|---|
| composição | $(t_1 + \hat{q}_1 \odot t_2, \ \hat{q}_1 \cdot \hat{q}_2)$ |
| inversa | $(-\hat{q}^* \odot t, \ \hat{q}^*)$ |
| identidade | $(0_3, 1)$ |
| transformação de vetor | $\hat{q} \odot v + t$ |

Em que $\cdot: S^3 \times S^3 \rightarrow S^3$ é o produto de quatérnios e
$\odot: S^3 \times \mathbb{R}^3 \rightarrow \mathbb{R}^3$ é a transformação de vetor.

# Tópicos avançados

## Distância

Uma métrica de distância própria satisfaz:
- $d(x,x) = 0$
- $d(x,y) = d(y,x)$ (simetria)
- $d(x,z) \leq d(x,y) + d(y,z)$ (desigualdade triangular)

Para translação:
$$d(p_1, p_2) = ||p_1 - p_2||$$

### Distância entre orientações

Diferentemente da distância de translação, ela tem um limite superior.
$$d(R_1, R_2) = ||I - R_1R_2^\top|| \in [0,2]$$
$$d(R_1, R_2) = ||\log R_1R_2^\top|| \in [0, \pi]$$

### Distância entre quatérnios

$$d(\hat{q}_1, \hat{q}_2) = 1 - |\hat{q}_1 \diamond \hat{q}_2| \in [0,1]$$
$$d(\hat{q}_1, \hat{q}_2) = 2\arctan\frac{||\hat{q}_1 - \hat{q}_2||}{||\hat{q}_1 + \hat{q}_2||} \in \left[0,\frac{\pi}{2}\right]$$

Em que $\diamond$ é o produto interno para quatérnios unitários:
$\hat{q}_1 \diamond \hat{q}_2 = h_1h_1' + h_2h_2' + h_3h_3' + h_4h_4' \in \mathbb{R}$

⚠️ Mapeamento duplo: $\hat{q}$ e $-\hat{q}$ representam a **mesma** rotação, logo
$d(\hat{q},-\hat{q}) = 0$. Garanta sempre parte escalar não-negativa (trocando pelo conjugado
quando necessário).

### Aplicação

![campos potenciais](./media/potential-fields.png)

## Normalização

> Padrão: o IEEE-754 de precisão dupla (64 bits) tem cerca de 16 dígitos decimais de precisão.

Depois de muitas composições, o erro numérico acumulado faz a matriz deixar de ser ortonormal.
Assumindo $R = \begin{bmatrix}c_0 & c_1 & c_2\end{bmatrix}$ e que a terceira coluna tem a direção
correta:
$$c_2' = c_2$$

Depois, tornamos todas ortogonais:
$$c_0' = c_1 \times c_2' \quad\quad c_1' = c_2' \times c_0'$$

Por fim, precisam ter magnitude unitária:
$$c_i'' = \frac{c_i'}{||c_i'||}, \quad i = 0,1,2$$

### Normalização em quatérnios

$$\hat{q}' = \frac{\hat{q}}{||\hat{q}||}$$

💡 Bem mais barato: 4 números em vez de 9, uma divisão em vez de dois produtos vetoriais.
Em bibliotecas, costuma-se sobrecarregar um operador (por exemplo `@`) com esse tratamento.