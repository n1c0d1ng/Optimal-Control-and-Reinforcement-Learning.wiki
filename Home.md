
##  [[Mathematische Modellierung]]

### Roboterdynamik

Nach dem Prinzip der kleinsten Wirkung \cite{siciliano2010} mit $L= T-V$,
wobei $T$ die kinetische Energie und $V$ die potenzielle Energie ist,  erhält man die Euler-Lagrange Gleichungen:

$$
\begin{align*}
  \delta  \int L(t,q,\dot{q}) dt = 0 \Rightarrow  \frac{d}{dt} \frac{\partial T}{\partial \dot{q}} - \frac{\partial T}{\partial q} + \frac{\partial V}{\partial q}  = 0
\end{align*}
$$

Für ein Starkörpersystem (rigid body system) können wir die kinetische Energie $T$ wie folgt ausdrücken: \cite{spong2004}

$$
\begin{align*}
    T = \frac{1}{2} \dot{q}^T M(q) \dot{q} \quad \text{ with } M(q) \text{: Inertia matrix}
\end{align*}
$$

Die Massenträgheitsmatrix (Inertia Matrix) $M(\textbf{q})$ lässt sich berechnen mittels der 
kinetischen Energie $T$ des Systems:

$$
\begin{align*}
    M(\textbf{q}) 
    &=
    \sum_{i=1}^n m_i J_{v_i}^T J_{v_i} + J_{\omega_i}^T I_i J_{\omega_i} 
    \quad
    J_v = \frac{\partial \textbf{r}}{\partial \textbf{q}} 
    \quad 
    J_\omega = \frac{\partial \boldsymbol{\omega}}{\partial \dot{\textbf{q}}}
\end{align*}
$$

wobei $m_i$ die MAsse von link $i$ ist, $I_i$ ist der Trägheitstensor (inertia tensor) von link $i$,
$J_{v_i}$ ist die Geschwindigkeitsmatrix (linear velocity Jacobian) von link $i$, 
and $J_{\omega_i}$ ist die Winkelgeschwindigkeitsmatrix (angular velocity Jacobian) von link $i$.

### Two Link Revolute Manipulator

In generalisierten Koordinaten ($q_1 = \theta_1$, $q_2 = \theta_2$) für den Two-Link Revolute Manipulator:

<p align="center">
  <img src="https://github.com/user-attachments/assets/de56cbcf-7819-44b9-a028-ebb1bc0afab3" width="400" />
</p>

$$
\begin{align*}
    r_1
    =
    \begin{pmatrix}
        a_1 \cdot \cos({\color{green}\theta_1}) \\ 
        a_1 \cdot \sin({\color{green}\theta_1}) \\
        0
    \end{pmatrix}
    \;
    r_2
    = 
    \begin{pmatrix}
        l_1 \cdot \cos({\color{green}\theta_1}) 
        + a_2 \cos({\color{green}\theta_1} + {\color{red}\theta_2}) \\
        l_1 \cdot \sin({\color{green}\theta_1}) 
        + a_2 \sin({\color{green}\theta_1} + {\color{red}\theta_2}) \\
        0
    \end{pmatrix}
\end{align*}
$$

lassen sich die Jacobi-Matrizen $J_{v_i}$ und $J_{\omega_i}$ berechnen und damit 
die Massenträgheitsmatrix $M(q)$. Einsetzen dieser Matrix in die Euler-Lagrange-Gleichung
erhalten wir folgende Bewegungsgleichung für den Roboter:

$$
M(q) \ddot{q} + C(q, \dot{q}) \dot{q} + G(q) = u 
$$

wobei $C$ die Coriolismatrix, $G$ der Gravitationsvektor und $u$ die äußere Kraft der Motoren an den Links bezeichnet. 


##  [[Optimal Control]]

Wir formulieren das standard Problem der optimalen Steuerung wie folgt:
Sei $[t_0,t_f]$ ein festes Zeitintervall und

$$
    \begin{align*}
        \Phi &: \mathbb{R}^{n_{x}} \to \mathbb{R}, \\
        L &: [t_0,t_f] \times \mathbb{R}^{n_{x}}  \to \mathbb{R},  \\
        f &: [t_0,t_f] \times \mathbb{R}^{n_{x}} \times \mathbb{R}^{n_{u}} 
        \to \mathbb{R}^{n_{x}}
    \end{align*}
$$

hinreichend glatt und $\mathcal{U} \subset \mathbb{R}^{n_{u}}$ eine abgeschlossene, konvexe, nicht leere Menge.

$$
\min_{u} \int_{t_0}^{t_f} L(t,x(t),u(t)) dt + \Phi(x(t_f))
$$

unter $x \in W_{1,\infty}^{n_{x}}([t_0,t_f]),u \in L_{\infty}^{n_{u}}([t_0,t_f])$ und der Dynamik

$$
\dot{x}(t) = f(t,x(t),u(t)), \; x(t_0) = x_0, \; u(t) \in \mathcal{U} 
$$

Die notwendigen Optimalitätsbedingungen (Minimumprinzip): $H[t]:= L+p \cdot f$

$$
\begin{align*}
\dot{p} &= -H_{x} \quad p(t_f) = \Phi_{x}(x(t_f)) \\
\dot{x} &= H_p = f \quad x(t_0) = x_0 \\
u &= \text{argmin}_{u \in \mathcal{U}} H(t,x,u,p)
\end{align*}
$$

### Linearisation Method

Sei 

$$
\begin{align*}
        \underbrace{
            \begin{bmatrix}
                \dot{\textbf{q}} \\ 
\ddot{\textbf{q}}
            \end{bmatrix}
    }_{
        \dot{\textbf{x}}
    }
    =
        \underbrace{
        \begin{bmatrix}
            \dot{q} \\
            M^{-1}(q) 
            \left[ 
                u - C(q, \dot{q}) \dot{q} - G(q) 
                \right]
        \end{bmatrix}
    }_{
        f(x,u)
    }
\end{align*}
$$

Wir linearisieren das System um einen Arbeitspunkt $(x^{ *},u^{ *})$:

$$
\dot{x} = f(x,u) \approx \underbrace{f(x^{ *},u^{ *})}_{= 0} + \underbrace{\frac{\partial f}{\partial x}(x^{ *},u^{ *})}_{A(x^{ *},u^{ *})} \underbrace{(x-x^{ *})}_{= \bar{x}} + \underbrace{\frac{\partial f}{\partial u}(x^{ *},u^{ *})}_{B(x^{ *},u^{ *})} \underbrace{(u-u^{ *})}_{= \bar{u}} = A(x^{ *},u^{ *}) \bar{x} + B(x^{ *},u^{ *}) \bar{u}
$$


Wir erhalten das lineare System:

$$
\begin{align*}
    \bar{x}(t) = A \bar{x}(t) + B \bar{u}(t) 
    \; 
    \bar{x} = 0 \Leftrightarrow x = x^* 
\end{align*}
$$


Unter der Annahme $f(x^{ *},u^{ *}) = 0$ erhalten wir $\ddot{q}^{ *} = \dot{q}^{ *} = 0$. 
Somit erhalten wir die konkreten Ableitungen für unseren Roboter:

$$
A =
\begin{bmatrix}
0 & 1 \\
M^{-1}(q^{ *}) 
\left[-\frac{\partial G}{\partial q}(q^{ *}) \right] & 0
\end{bmatrix}
\quad
B =
\begin{bmatrix}
0 \\
M^{-1}(q^{ *})
\end{bmatrix}
$$


### Solving using LQR

Wir können das nichtlineare Problem:

$$
\min_u \int_0^\infty (q - q_f)^T Q (q - q_f) + (u - u_f)^T R (u- u_f) dt
$$

unter der Nebenbedingung 

$$
M(q) \ddot{q} + C(q,\dot{q}) \dot{q} + G(q) = u \quad u_f - G(q_f) = 0
$$

mittels des linearisierten Problems lösen:

$$
\min_{\bar{u}} \int_0^\infty \bar{x}^T Q \bar{x} + \bar{u}^T R \bar{u} dt \quad \frac{d}{dt} \bar{x}(t) = A \bar{x} + B \bar{u}
$$

wobei $\bar{x} = x - x_f$ und $\bar{u} = u - u_f$ gilt. Die Lösung $K$ der Riccati-Gleichung
with  and . The solution $K$ of the Riccati equation:

$$
Q - K B R^{-1} B^T K + KA + A^T K = 0 
$$

liefert die optimale Feedback-Steuerung:

$$
\begin{bmatrix}
u_{i} \\
x_{i+1} 
\end{bmatrix}
=\begin{bmatrix}
G(q_f) - R^{-1} B^T K (x_i - x_f) \\
x_i + h \cdot f(x_i, u_i) 
\end{bmatrix}
$$


### Gradient Methods

Wir können das ursprüngliche nichtlineare Steuerungsproblem lösen:

$$
\min_{u} J(u) = \min_{u} \int_{t_0}^{t_f} \underbrace{(u - u_f)^T \cdot R \cdot (u - u_f)}_{L(u)} dt + \underbrace{(q(t_f) - q_f)^T \cdot Q \cdot (q(t_f) - q_f)}_{\Phi(x(t_f))} \quad 
$$

unter der Dynamik:

$$
\underbrace{\frac{d}{dt} \begin{bmatrix} 
q \\
\dot{q}
\end{bmatrix}}_{\dot{x}} = 
\underbrace{\begin{bmatrix}
\dot{q} \\
M^{-1}(q) \cdot ( - C(q,\dot{q}) \cdot \dot{q} - G(q) + u )
\end{bmatrix}}_{f(x,u)}
= \begin{bmatrix}
f_1 (\dot{q}_1) \\
f_2 (\dot{q}_2) 
\end{bmatrix}
$$

Die adjungierte Gleichung lautet: $p'(t) = - H_x$

$$
\dot{p} = - f_x^T \cdot p, \quad p(t_f) 
= \begin{bmatrix}
2 Q (q(t_f) - q_f) \\
0
\end{bmatrix}
$$

Der Gradient der Hamiltonfunktion lautet: $\nabla J(u) = H_u = L_u + f_u^T \cdot p$

$$
\nabla J(u)
= 2 R \cdot (u - u_f) +     
\begin{bmatrix}
0_2 \\
M^{-1}(q)
\end{bmatrix} \cdot 
\begin{bmatrix}
p_{q} \\
p_{\dot{q}}
\end{bmatrix}
= 2 R \cdot (u - u_f) + M^{-1}(q) p_{\dot{q}}
$$

![](https://img.shields.io/badge/-INFO-%238B0000) Hierbei bezeichnen $p_{q},p_{\dot{q}}$ keine partiellen Ableitungen sondern die entsprechende Adjungierte Variable zum Zustand $q, \dot{q}$.


1. Forward Integration State Equation
    
$$
x_{i+1} = x_i + h \cdot f(x_i,u_i) \Rightarrow X = \\{ x_0, \ldots, x_N \\}
$$

2. Backward integration Adjoint Equation

$$
p_N = 
\begin{bmatrix}
2 Q (q(t_f) - q_f) \\
0
\end{bmatrix} 
\quad
p_{i-1} 
= p_{i} + h f_x (x_{i-1},u_{i-1})^T 
\cdot p_{i}
$$

![](https://img.shields.io/badge/-WEIL-%23006400) Beachte $f_x$ ist die Ableitung der Dynamik 

$$
f_x = 
\frac{\partial \begin{bmatrix}
\dot{q} \\ 
\ddot{q}
\end{bmatrix}}{\partial \begin{bmatrix}
q & \dot{q}
\end{bmatrix}}
= \begin{bmatrix}
\frac{\partial \dot{q}}{\partial q} & \frac{\partial \dot{q}}{\partial \dot{q}} \\
\frac{\partial \ddot{q}}{\partial q} & \frac{\partial \ddot{q}}{\partial \dot{q}}
\end{bmatrix}
= \begin{bmatrix}
0_2 & 1_2 \\
\frac{\partial \ddot{q}}{\partial q} & \frac{\partial \ddot{q}}{\partial \dot{q}}
\end{bmatrix}
$$

Finite Differenzen zur Berechnung der Ableitungen

$$
x_{\pm} = x \pm \epsilon \cdot e_j \qquad
\frac{\partial \ddot{q}}{\partial x_j}
\approx
\frac{\ddot{q}(x_{+}) - \ddot{q}(x_{-})}{2 \epsilon}
\Rightarrow 
P = \\{ p_0, \ldots, p_N \\}
$$

3. Gradientenverfahren mit der Armijo-Schrittweite $a_j$

$$
u_{i+1} = u_i - \alpha_j \cdot 
\left[
2 R \cdot (u_i - u_f) + M^{-1}(q_i) \cdot P_{\dot{q},i}
\right]  
\quad i = 0, \ldots, N-1
$$


##  [[Reinforcement Learning]]
