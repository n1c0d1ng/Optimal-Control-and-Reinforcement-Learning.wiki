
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

We can also solve the optimal control problem 

$$
\begin{align*}
    \min_{\bm{u}} &\int_{t_0}^{t_f} (\bm{u} - \bm{u}_f)^T \cdot R \cdot (\bm{u} - \bm{u}_f) \dt + \Phi(\bm{x}(t_f)) \\
    \Phi(\bm{x}(t_f)) &= (\bm{q}(t_f) - \bm{q}_f)^T \cdot Q \cdot (\bm{q}(t_f) - \bm{q}_f) \\
    \dot{\bm{x}} = f(\bm{x},\bm{u}) 
    &=  
    \begin{bmatrix}
        \dot{\bm{q}} \\
        M^{-1}(\bm{q}) \cdot ( - C(\bm{q},\dot{\bm{q}}) \cdot \dot{\bm{q}} - G(\bm{q}) + \bm{u} )
    \end{bmatrix}
\end{align*}
$$

The adjoint equation is given by:

$$
\begin{align*}
    \dot{\bm{p}} 
    =
    -
    \frac{\partial f}{\partial \bm{x}}^T \cdot \bm{p},
    \quad
    \bm{p}(t_f) 
    = \begin{bmatrix}
        2 Q (\bm{q}(t_f) - \bm{q}_f) \\
        \bm{0}
    \end{bmatrix}
\end{align*}
$$

The gradient of the Hamiltonian is given by:

$$
\begin{align*}
    \nabla J(\bm{u})
    =
    2 R \cdot (\bm{u} - \bm{u}_f) +     
    \begin{bmatrix}
        \bm{0}_2 \\
        M^{-1}(\bm{q})
    \end{bmatrix} \cdot 
    \begin{bmatrix}
        \bm{p}_{\bm{q}} \\
        \bm{p}_{\dot{\bm{q}}}
    \end{bmatrix}
\end{align*}
$$


1. Forward integration of the state equation
    
$$
    \begin{align*}
        \bm{x}_{i+1} = \bm{x}_i + h \cdot f(\bm{x}_i, \bm{u}_i) \Rightarrow \bm{X} = \{\bm{x}_0, \ldots, \bm{x}_N\}
    \end{align*}
$$

2. Backward integration of the adjoint equation

$$
    \begin{align*}
        \bm{p}_N 
        &= 
        \begin{bmatrix}
            2 Q (\bm{q}(t_f) - \bm{q}_f) \\
            \bm{0}
        \end{bmatrix} 
        \bm{p}_{i-1} 
        = \bm{p}_{i} + h  \cdot
        \begin{bmatrix}
           \bm{0}_2 & I_2 \\
            \frac{\partial \ddot{\bm{q}}}{\partial \bm{q}}
           &
           \frac{\partial \ddot{\bm{q}}}{\partial \dot{\bm{q}}}
        \end{bmatrix}
        \cdot \bm{p}_{i}
    \end{align*}
$$

    using finite differences to compute 

$$
    \begin{align*}
        \bm{x}_{\pm}  &= \bm{x} \pm \epsilon \cdot \bm{e}_j \; 
        \frac{\partial \ddot{\bm{q}}}{\partial x_j}
        \approx
        \frac{\ddot{\bm{q}}(\bm{x}_{+}) - \ddot{\bm{q}}(\bm{x}_{-})}{2 \epsilon}
        \Rightarrow 
        \bm{P} = \{\bm{p}_0, \ldots, \bm{p}_N\}
    \end{align*}
$$

3. Gradient descent for $i = 0, \ldots, N-1$:

$$
    \begin{align*}
        \bm{u}_{i+1} &= \bm{u}_i - \alpha_j \cdot 
        \left[
            2 R \cdot (\bm{u}_i - \bm{u}_f) + M^{-1}(\bm{q}_i) \cdot \bm{P}_{\dot{\bm{q}},i}
        \right]  
    \end{align*}
$$

    by using the armijo rule to $\alpha_j$.

##  [[Reinforcement Learning]]
