
##  [[Mathematische Modellierung]]

### Roboterdynamik

We use the principle of least action \cite{siciliano2010} with $L= T-V$ 
where $T$ is the kinetic energy and $V$ is the potential energy to get the Euler-Lagrange equations:

$$
\begin{align*}
  \delta  \int L(t,\bm{q},\dot{\bm{q}}) \dt = 0 \Rightarrow  \frac{d}{dt} \frac{\partial T}{\partial \dot{\bm{q}}} - \frac{\partial T}{\partial \bm{q}} + \frac{\partial V}{\partial \bm{q}}  = 0
\end{align*}
$$

For a rigid body system, we can express the kinetic energy $T$ as: \cite{spong2004}

$$
\begin{align*}
    T = \frac{1}{2} \dot{\bm{q}}^T M(\bm{q}) \dot{\bm{q}} \text{with } M(\bm{q}) &\text{: Inertia matrix}
\end{align*}
$$

We can compute the Inertia matrix $M(\bm{q})$ using the kinetic energy $T$ of the system:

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

where $m_i$ is the mass of link $i$, $I_i$ is the inertia tensor of link $i$,
$J_{v_i}$ is the linear velocity Jacobian of link $i$, 
and $J_{\omega_i}$ is the angular velocity Jacobian of link $i$.

### Two Link Revolute Manipulator

We use the generalized coordinates $\bm{q} = \begin{bmatrix} \gruen{\theta_1}, \rot{\theta_2} \end{bmatrix}$ for the two-link revolute manipulator.

<p align="center">
  <img src="https://github.com/user-attachments/assets/de56cbcf-7819-44b9-a028-ebb1bc0afab3" width="400" />
</p>

$$
\begin{align*}
    \bm{r}_1
    =
    \begin{pmatrix}
        a_1 \cdot \cos(\gruen{\theta_1}) \\
        a_1 \cdot \sin(\gruen{\theta_1}) \\
        0
    \end{pmatrix}
    \;
    \bm{r}_2
    =
    \begin{pmatrix}
        l_1 \cdot \cos(\gruen{\theta_1}) 
        + a_2 \cos(\gruen{\theta_1} + \dunkelrot{\theta_2}) \\
        l_1 \cdot \sin(\gruen{\theta_1}) 
        + a_2 \sin(\gruen{\theta_1} + \dunkelrot{\theta_2}) \\
        0
    \end{pmatrix}
\end{align*}
$$

we can derive the Jacobians $J_{v_i}$ and $J_{\omega_i}$ and thus the inertia matrix $M(\bm{q})$.
Plugging $M(\bm{q})$ into the Euler-Lagrange equations,
we have the following equations of motion for a robotic manipulator:
%
\begin{align*}
    M(\bm{q}) \ddot{\bm{q}} &+ C(\bm{q}, \dot{\bm{q}}) \dot{\bm{q}} + G(\bm{q}) = \bm{\tau} \\
    C(\bm{q}, \dot{\bm{q}}) &\text{: Coriolis and centrifugal matrix} \\
    G(\bm{q}) &\text{: Gravity vector} \\
    \bm{u} &\text{: Joint torques}
\end{align*}

##  [[Optimal Control]]

Our formulation of an optimal control problem is based on the procedure outlined in \cite{gerdts2012}.
Let $[t_0,t_f]$ be a fixed time interval,

$$
    \begin{align*}
        \Phi &: \mathbb{R}^{n_{\bm{x}}} \to \mathbb{R}, \\
        L &: [t_0,t_f] \times \mathbb{R}^{n_{\bm{x}}}  \to \mathbb{R},  \\
        f &: [t_0,t_f] \times \mathbb{R}^{n_{\bm{x}}} \times \mathbb{R}^{n_{\bm{u}}} 
        \to \mathbb{R}^{n_{\bm{x}}}
    \end{align*}
$$

sufficient smooth functions and $\mathcal{U} \subset \mathbb{R}^{n_{\bm{u}}}$ a closed convex non-empty set. 

$$
\min_{u} \int_{t_0}^{t_f} L(t,x(t),u(t)) \dt + \Phi(x(t_f))
$$

with respect to $\bm{x} \in W_{1,\infty}^{n_{\bm{x}}}([t_0,t_f]), \bm{u} \in L_{\infty}^{n_{\bm{u}}}([t_0,t_f])$ and subject to

$$
\dot{\bm{x}}(t) = f(t,\bm{x}(t),\bm{u}(t)), \; \bm{x}(t_0) = \bm{x}_0, \; \bm{u}(t) \in \mathcal{U} 
$$

The necessary conditions for optimality are given by minimimum principle:

$$
\begin{align*}
    \dot{\bm{p}} = -H_{\bm{x}} \; \bm{p}(t_f) = \Phi_{\bm{x}}(\bm{x}(t_f)) \\
    H(t,\bm{x},\bm{u},\bm{p}) = L(t,\bm{x},\bm{u}) + \bm{p}^T f(t,\bm{x},\bm{u}) \\
    \bm{u} = \argmin_{\bm{u} \in \mathcal{U}} H(t,\bm{x},\bm{u},\bm{p})
\end{align*}
$$

### Linearisation Method
Let 
$\textbf{x} = 
\begin{bmatrix}
    \textbf{q} \\
    \dot{\textbf{q}}
\end{bmatrix}$ we use the state space 
representation of the manipulator dynamics (compare \cite{ICIIECS2017}).

$$
\begin{align*}
        \underbrace{
            \begin{bmatrix}
                \dot{\textbf{q}} \\ \ddot{\textbf{q}}
            \end{bmatrix}
    }_{
        \dot{\textbf{x}}
    }
    =
        \underbrace{
        \begin{bmatrix}
            \dot{\textbf{q}} \\
            M^{-1}(\textbf{q}) 
            \left[ 
                \bm{u} - C(\textbf{q}, \dot{\textbf{q}}) \dot{\textbf{q}} - G(\textbf{q}) 
                \right]
        \end{bmatrix}
    }_{
        f(\textbf{x}, \bm{u})
    }
\end{align*}
$$

We linearize the system around an operating point:

$$
\begin{align*}
    \dot{\bm{x}} 
    &= f(\bm{x},\bm{u}) \\
    &\approx \underbrace{f(\bm{x}^*,\bm{u}^*)}_{= 0} + 
    \underbrace{\frac{\partial f}{\partial x}(\bm{x}^*,\bm{u}^*)}_{A(\bm{x}^*,\bm{u}^*)}(\bm{x}-\bm{x}^*) 
    + \underbrace{\frac{\partial f}{\partial u}(\bm{x}^*,\bm{u}^*)}_{B(\bm{x}^*,\bm{u}^*)}(\bm{u}-\bm{u}^*) 
    \\
    &= A(\bm{x}^*,\bm{u}^*) \bar{\bm{x}} + B(\bm{x}^*,\bm{u}^*) \bar{\bm{u}}
\end{align*}
$$

We get the equivalent linear system:

$$
\begin{align*}
    \bar{\bm{x}}(t) = A \bar{\bm{x}}(t) + B \bar{\bm{u}}(t) 
    \; 
    \bar{\bm{x}} = \bm{0} \Leftrightarrow \bm{x} = \bm{x}^* 
\end{align*}
$$

By assuming $f(\bm{x}^*,\bm{u}^*) = \bm{0}$ we get $\ddot{\bm{q}^*} = \dot{\bm{q}^*} = \bm{0}$. Thus we have the following derivates for our specific two link manipulator:

$$
\begin{align*}
    A &=
        \begin{bmatrix}
        \bm{0} & I \\
        M^{-1}(\bm{q}^*) 
        \left[
            -\frac{\partial G}{\partial \bm{q}}(\bm{q}^*) 
        \right]
        & 
        \bm{0}
    \end{bmatrix}   
    \;
    B =
        \begin{bmatrix}
            \bm{0} \\
            M^{-1}(\bm{q}^*)
        \end{bmatrix}
\end{align*}
$$

### Solving using LQR

We can solve the nonlinar optimal control problem

$$
\begin{align*}
    \min_u & \int_0^\infty 
            (\bm{q} - \bm{q}_f)^T Q (\bm{q} - \bm{q}_f) 
            + (\bm{u} - \bm{u}_f)^T R (\bm{u} - \bm{u}_f) \dt \\
            	\textsf{s.t. } & M(\bm{q}) \ddot{\bm{q}} 
                + C(\bm{q},\dot{\bm{q}}) \dot{\bm{q}} 
                + G(\bm{q}) = \bm{u};
                \quad
                \bm{u}_f - G(\bm{q}_f) = \bm{0} 
\end{align*}
$$

by solving the linearized problem using LQR:

$$
\begin{align*}
    \min_{\bar{\bm{u}}} & \int_0^\infty 
            \bar{\bm{x}}^T Q \bar{\bm{x}} + \bar{\bm{u}}^T R \bar{\bm{u}} \dt 
            \quad\dot{\bar{\bm{x}}} = A \bar{\bm{x}} + B \bar{\bm{u}};
\end{align*}
$$

with $\bar{\bm{x}} = \bm{x} - \bm{x}_f$ and $\bar{\bm{u}} = \bm{u} - \bm{u}_f$. The solution $K$ of the Riccati equation:

$$
\begin{align*}
    Q - K B R^{-1} B^T K + KA + A^T K = 0 
\end{align*} 
$$

gives us the optimal feedback law: 

$$
\begin{align*}
    \bm{u}_i &= G(\bm{q}_f) - R^{-1} B^T K (\bm{x}_i - \bm{x}_f) \\
    \bm{x}_{i+1} &= \bm{x}_i + h \cdot f(\bm{x}_i, \bm{u}_i)  
\end{align*}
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
