## Roboterdynamik

Herleitung der Euler-Lagrange-Gleichung: 

*  Aus Newtons 2nd Law erhalten wir: $\sum \text{Kräfte} = m \ddot{x}$

$$
f - mg = m \ddot{x} = \frac{\mathrm{d}}{dt} \left[m {\color{red}\dot{x}} \right]
$$

*  Für die Potenzielle Energie $V = mgh$ und die Kinetische Energie $T = \frac{1}{2} m \dot{x}(t)^2$ mit $L = T - V = \frac{1}{2}m \dot{x}(t)^2 -mg x(t)$

$$
f - \frac{\mathrm{\partial}}{\partial x} \left[ mg x(t) \right] = \frac{\mathrm{d}}{dt} {\color{red} \frac{\partial}{\partial \dot{x}} } 
\left[m {\color{red} \frac{1}{2} \dot{x}(t)^2 } \right]
\Rightarrow 
f {\color{yellow} - \frac{\partial V}{\partial x}} = \frac{\mathrm{d}}{dt} {\color{red} \frac{\partial T}{\partial \dot{x}}}
\Rightarrow f = \frac{\mathrm{d}}{dt} {\color{red} \frac{\partial L}{\partial \dot{x}} } - {\color{yellow} \frac{\partial L}{\partial x} }
$$

* Für generalisierte Koordinaten $\textbf{q} = \theta \in \mathbb{R}^n$ und $L = T - V$ erhalten wir dann die Form:

$$
\frac{d}{dt} \left( \frac{\partial T}{\partial \dot{\textbf{q}}_{i}}  \right) - \frac{\partial T}{\partial \textbf{q}_i}  + \frac{\partial V}{\partial\textbf{q}_i} = \tau_i \quad i=1, \cdots , n
$$


***

* Für die kinetische Energie eines starren Körpers gilt:

$$
T = \frac{1}{2} m \textbf{v}^T \textbf{v} + \frac{1}{2} \boldsymbol{\omega}^T I \boldsymbol{\omega}
$$

Wobei $\textbf{v}$ die Geschwindigkeit des Schwerpunkts, $\omega$ die Winkelgeschwindigkeit 
und $I$ der Trägheitstensor bezüglich des Schwerpunkts ist.

*  Für den Trägheitstensor gilt:

$$
I = \int_V \rho(\textbf{r}) [(\textbf{r} \cdot \textbf{r}) \textbf{1} - \textbf{r} \otimes \textbf{r}] \mathrm{d}V 
$$

Für ein Mehrkörpersystem mit generalisierten 
Koordinaten $\textbf{q}$ lässt sich die Gesamtenergie in 
kompakter Form schreiben als:

$$
T = \frac{1}{2} \dot{\textbf{q}}^T M(\textbf{q}) \dot{\textbf{q}}
$$

wobei $M(\textbf{q})$ die konfigurationsabhängige Massenmatrix ist, 
die alle Massen und Trägheiten der einzelnen Glieder erfasst.

*  Für die Geschwindigkeiten gilt mittels der Kettenregel:

$$
    \textbf{v} = J_v(\textbf{q}) \dot{\textbf{q}} \quad \text{und} \quad
    \boldsymbol{\omega} = J_\omega(\textbf{q}) \dot{\textbf{q}}
    \quad
    J_v = \frac{\partial \textbf{r}}{\partial \textbf{q}} 
    \quad \text{und} \quad  
    J_\omega = \frac{\partial \boldsymbol{\omega}}{\partial \dot{\textbf{q}}}
$$

*  Einsetzen in die kinetische Energie liefert:

$$
T = \frac{1}{2} m (J_v \dot{\textbf{q}})^T (J_v \dot{\textbf{q}}) + \frac{1}{2} (J_\omega \dot{\textbf{q}})^T I (J_\omega \dot{\textbf{q}}) = \frac{1}{2} \dot{\textbf{q}}^T (m J_v^T J_v) \dot{\textbf{q}} \frac{1}{2} \dot{\textbf{q}}^T (J_\omega^T I J_\omega) \dot{\textbf{q}} = \frac{1}{2} \dot{\textbf{q}}^T \underbrace{\left( m J_v^T J_v + J_\omega^T I J_\omega \right)}_{M(\textbf{q})} \dot{\textbf{q}}
$$

Die Gesamtenergie setzt sich zusammen aus der Summe der Energien aller $n$ Glieder:

$$
\begin{align*}
    M(\textbf{q}) 
    &=
    \sum_{i=1}^n m_i J_{v_i}^T J_{v_i} + J_{\omega_i}^T I_i J_{\omega_i} 
\end{align*}
$$

##  Two Link Revolute Manipulator

Schematischer Aufbau unseres Roboters:

<p align="center">
  <img src="https://github.com/user-attachments/assets/de56cbcf-7819-44b9-a028-ebb1bc0afab3" width="600" />
</p>

Für die Koordinaten der Schwerpunkte gilt: 

$$
\begin{align*}
    \begin{pmatrix}
        x_1 \\
        y_1 \\
        z_1
    \end{pmatrix}
    =
    \begin{pmatrix}
        a_1 \cdot \cos({\color{green}\theta_{1}}) \\
        a_1 \cdot \sin({\color{green}\theta_{1}}) \\
        0
    \end{pmatrix}
    \quad
    \begin{pmatrix}
        x_2 \\
        y_2 \\  
        z_2
    \end{pmatrix}
    =
    \begin{pmatrix}
        l_1 \cdot \cos({\color{green}\theta_{1}}) 
        + a_2 \cos({\color{green}\theta_{1}} + {\color{red}\theta_{2}}) \\
        l_1 \cdot \sin({\color{green}\theta_{1}}) 
        + a_2 \sin({\color{green}\theta_{1}} + {\color{red}\theta_{2}}) \\
        0
    \end{pmatrix}
\end{align*}
$$


***

### Formulierung der Massenmatrix

Für die Massenmatrix gilt hier:

$$
\begin{align*}
    M(\textbf{q}) 
    = m_1 J_{v_{{\color{green}1}}}^T J_{v_{{\color{green}1}}} 
    + J_{\omega_{{\color{green}1}}}^T I_1 J_{\omega_{{\color{green}1}}}  
    + m_2 J_{v_{{\color{red}2}}}^T J_{v_{{\color{red}2}}} 
    + J_{\omega_{{\color{red}2}}}^T I_2 J_{\omega_{{\color{red}2}}} 
\end{align*}
$$

Hierbei bezeichnet $J$ die Jacobi-Matrix, $I_i$ den Trägheitstensor und $m_i$ die Masse des $i$-ten Links.

$$
J_{v_1} =
    \frac{\partial \textbf{r}_1}{\partial \textbf{q}}
    =
    \frac{\partial (x_1,y_1,z_1)}{\partial ({\color{green}\theta_1}, {\color{red}\theta_2})}
    =
    \begin{pmatrix}
        \frac{\partial x_1}{\partial {\color{green}\theta_1}} 
        & \frac{\partial x_1}{\partial {\color{red}\theta_2}} \\
        \frac{\partial y_1}{\partial {\color{green}\theta_1}} 
        & \frac{\partial y_1}{\partial {\color{red}\theta_2}} \\
        \frac{\partial z_1}{\partial {\color{green}\theta_1}} 
        & \frac{\partial z_1}{\partial {\color{red}\theta_2}} 
    \end{pmatrix}
    =
    \begin{pmatrix}
        -a_1 \sin({\color{green}\theta_1}) & 0 \\
        a_1 \cos({\color{green}\theta_1}) & 0 \\
        0 & 0
    \end{pmatrix}
$$

$$
J_{v_2} =
    \frac{\partial \textbf{r}_2}{\partial \textbf{q}}
    =
    \frac{\partial (x_2,y_2,z_2)}{\partial (\gruen{\theta_1}, {\color{red}\theta_2})}
    =
    \begin{pmatrix}
        \frac{\partial x_2}{\partial {\color{green}\theta_1}} 
        & \frac{\partial x_2}{\partial {\color{red}\theta_2}} \\
        \frac{\partial y_2}{\partial {\color{green}\theta_1}} 
        & \frac{\partial y_2}{\partial {\color{red}\theta_2}} \\
        \frac{\partial z_2}{\partial {\color{green}\theta_1}}
        & \frac{\partial z_2}{\partial {\color{red}\theta_2}}
    \end{pmatrix} 
    =
    \begin{pmatrix}
        -l_1 \sin({\color{green}\theta_1}) - a_2 \sin({\color{green}\theta_1} + {\color{red}\theta_2}) 
        & -a_2 \sin({\color{green}\theta_1} + {\color{red}\theta_2}) \\
        l_1 \cos({\color{green}\theta_1}) + a_2 \cos({\color{green}\theta_1} + {\color{red}\theta_2}) 
        & a_2 \cos({\color{green}\theta_1} + {\color{red}\theta_2}) \\
        0 & 0
    \end{pmatrix}
$$


Für das Matrizenprodukt $J_{v_1}^T J_{v_1}$ gilt:

$$
    J_{v_1}^T J_{v_1} 
    = \begin{pmatrix}
        -a_1 \sin({\color{green}\theta_1}) & a_1 \cos({\color{green}\theta_1}) & 0 \\
        0 & 0 & 0
    \end{pmatrix}
    \cdot
    \begin{pmatrix}
        -a_1 \sin({\color{green}\theta_1}) & 0 \\
        a_1 \cos({\color{green}\theta_1}) & 0 \\
        0 & 0
    \end{pmatrix}
    = \begin{pmatrix}
        a_1^2 \sin^2({\color{green}\theta_1}) + a_1^2 \cos^2({\color{green}\theta_1}) & 0 \\
        0 & 0
    \end{pmatrix}
= \begin{pmatrix}
        a_1^2 & 0 \\
        0 & 0
\end{pmatrix}
$$

Für das Matrizenprodukt $J_{v_2}^T J_{v_2}$ gilt:

$$
\begin{align*}
    J_{v_2}^T J_{v_2} 
    &=
    \begin{pmatrix}
        -l_1 \sin({\color{green}\theta_1}) - a_2 \sin({\color{green}\theta_1} + {\color{red}\theta_2}) 
        & l_1 \cos({\color{green}\theta_1}) + a_2 \cos({\color{green}\theta_1} + {\color{red}\theta_2}) 
        & 0 \\
        -a_2 \sin({\color{green}\theta_1} + {\color{red}\theta_2}) 
        & a_2 \cos({\color{green}\theta_1} + {\color{red}\theta_2})
        & 0
    \end{pmatrix}
    \cdot
    \begin{pmatrix}
        -l_1 \sin({\color{green}\theta_1}) - a_2 \sin({\color{green}\theta_1} + {\color{red}\theta_2}) 
        & -a_2 \sin({\color{green}\theta_1} + {\color{red}\theta_2}) \\
        l_1 \cos({\color{green}\theta_1}) + a_2 \cos({\color{green}\theta_1} + {\color{red}\theta_2}) 
        & a_2 \cos({\color{green}\theta_1} + {\color{red}\theta_2}) \\
        0 & 0
    \end{pmatrix}
    \\
    &=
    \begin{pmatrix}
        (l_1^2 + a_2^2 + 2 l_1 a_2  \cos({\color{red}\theta_2})) 
        & (a_2^2 + l_1 a_2  \cos({\color{red}\theta_2})) \\
        (a_2^2 + l_1 a_2  \cos(\{\color{red}\theta_2})) 
        & a_2^2
    \end{pmatrix}
\end{align*}
$$

Für die Winkelgeschwindigkeiten setzen wir

$$
\omega_1 = \begin{pmatrix} 0 \\
 0  \\
{\color{green}\theta_1}' 
\end{pmatrix}
\quad
\omega_2 = 
\begin{pmatrix} 0 \\
 0 \\
{\color{green}\theta_1}' + {\color{red}\theta_2}' 
\end{pmatrix}
$$

*  Für die Jacobimatrizen bzgl. der Winkelgeschwindigkeiten gilt:

$$ 
\begin{align*}
    J_{\omega_1} &=
    \frac{\partial \omega_1}{\partial \dot{\textbf{q}}}
    =
    \frac{\partial (\omega_1)}{\partial ({\color{green}\theta_1}', {\color{red}\theta_2}')}
    =
    \begin{pmatrix}
        0 & 0 \\
        0 & 0 \\
        \frac{\partial \omega_1}{\partial {\color{green}\theta_1}'} 
        & \frac{\partial \omega_1}{\partial {\color{red}\theta_2}'} 
    \end{pmatrix}
    =
    \begin{pmatrix}
        0 & 0 \\
        0 & 0 \\
        {\color{green}1} & {\color{red}0}
    \end{pmatrix}
    \\
    J_{\omega_2} &=
    \frac{\partial \omega_2}{\partial \dot{\textbf{q}}}
    =
    \frac{\partial (\omega_2)}{\partial ({\color{green}\theta_1}', {\color{red}\theta_2}')}
    =
    \begin{pmatrix}
        0 & 0 \\
        0 & 0 \\
        \frac{\partial \omega_2}{\partial {\color{green}\theta_1}'} 
        & \frac{\partial \omega_2}{\partial {\color{red}\theta_2}'} 
    \end{pmatrix}
    =
    \begin{pmatrix}
        0 & 0 \\
        0 & 0 \\
        {\color{green}1} & {\color{red}1}
    \end{pmatrix}
\end{align*}
$$


***

Für den Trägheitstensor $I_i$ gilt:

$$
\begin{align*}
    I = 
    \begin{pmatrix}
        I_{xx} & I_{xy} & I_{xz} \\
        I_{yx} & I_{yy} & I_{yz} \\
        I_{zx} & I_{zy} & I_{zz}
    \end{pmatrix}   
    =
    \begin{pmatrix}
        \int (y^2 + z^2) \mathrm{d}m & -\int xy \mathrm{d}m & -\int xz \mathrm{d}m \\
        -\int yx \mathrm{d}m & \int (x^2 + z^2) \mathrm{d}m & -\int yz \mathrm{d}m \\
        -\int zx \mathrm{d}m & -\int zy \mathrm{d}m & \int (x^2 + y^2) \mathrm{d}m
    \end{pmatrix}
\end{align*}
$$

Für symmetrische Körper (z.B. Zylinder, Kugel, Quader) gilt: $I_{xy} = I_{xz} = I_{yz} = 0$ also erhalten wir eine Diagonalmatrix. 

$$
\begin{align*}
    I_i 
    =
    \begin{pmatrix}
        \int_ y^2 \mathrm{d}m & 0 & 0 \\
        0 & \int x^2 \mathrm{d}m & 0 \\
        0 & 0 & \int (x^2 + y^2) \mathrm{d}m
    \end{pmatrix}
    =
    \begin{pmatrix}
        \int_V \rho y^2 \mathrm{d}V & 0 & 0 \\
        0 & \int_V \rho x^2 \mathrm{d}V & 0 \\
        0 & 0 & \int_V \rho (x^2 + y^2) \mathrm{d}V
    \end{pmatrix}
\end{align*}
$$

Für die Massenmatrix $M(\textbf{q})$ gilt somit:

$$
\begin{align*}
    M(\textbf{q}) 
    &= m_1 J_{ v_{1} }^T J_{ v_{1} } 
    + J_{ \omega_{1} }^T I_1 J_{ \omega_{1} }  
    + m_2 J_{ v_{2} }^T J_{ v_{2} } 
    + J_{ \omega_{2} }^T I_2 J_{ \omega_{2} }    
    \\
    &=
    m_1 
    \begin{pmatrix}
        a_1^2 & 0 \\
        0 & 0
    \end{pmatrix}
    +
    \underbrace{
        \begin{pmatrix}
            0 & 0 & {\color{green}1} \\
            0 & 0 & {\color{red}0}
        \end{pmatrix}
        \cdot
        \begin{pmatrix}
            I_{1,xx} & 0 & 0 \\
            0 & I_{1,yy} & 0 \\
            0 & 0 & I_{1,zz}
        \end{pmatrix}}_{
        = 
        \begin{pmatrix}
            0 & 0 & I_{1,zz} \\
            0 & 0 & 0
        \end{pmatrix}
    }
    \cdot   
    \begin{pmatrix}
        0 & 0 \\
        0 & 0 \\
        {\color{green}1} & {\color{red}0}
    \end{pmatrix}
    \\
    &\quad +
    m_2
    \begin{pmatrix}
        (l_1^2 + a_2^2 + 2 l_1 a_2  \cos({\color{red}\theta_2})) 
        & (a_2^2 + l_1 a_2  \cos( {\color{red}\theta_2} ) ) \\
        (a_2^2 + l_1 a_2  \cos( {\color{red}\theta_2} ) ) 
        & a_2^2
    \end{pmatrix}
    \\
    &\quad +
    \underbrace{
        \begin{pmatrix}
            0 & 0 & {\color{green}1} \\
            0 & 0 & {\color{red}1}
        \end{pmatrix}
        \cdot
        \begin{pmatrix}
            I_{2,xx} & 0 & 0 \\
            0 & I_{2,yy} & 0 \\
            0 & 0 & I_{2,zz}
        \end{pmatrix}}_{
        = 
        \begin{pmatrix}
            0 & 0 & I_{2,zz} \\
            0 & 0 & I_{2,zz}
        \end{pmatrix}
    }   
    \cdot
    \begin{pmatrix}
        0 & 0 \\
        0 & 0 \\
        {\color{green}1} & {\color{red}1}
    \end{pmatrix}
    \\
    &=
    \begin{pmatrix}
        m_1 a_1^2 + I_{1,zz} + m_2 \cdot \left[ l_1^2 + a_2^2 + 2 l_1 a_2  \cos({\color{red}\theta_2}) \right] + I_{2,zz}
        & m_2 \left[ a_2^2 + l_1 a_2  \cos( {\color{red}\theta_2} ) \right] +I_{2,zz}  \\
        m_2 \left[ a_2^2 + l_1 a_2  \cos( {\color{red}\theta_2} ) \right] + I_{2,zz}
        & m_2 a_2^2 +I_{2,zz} 
    \end{pmatrix}
\end{align*}
$$

Die Trägheitselemente $I_{i,xx}$ und $I_{i,yy}$ sind nicht relevant.
Für unser Model verwenden wir den Standardansatz eines 
dünnen Stabes der Länge $l_i$ und Masse $m_i$. 
Somit gilt $z= y \approx 0$ und wir erhalten: $I_{i,xx} = I_{i,yy} =0$

$$
\begin{align*}
    I_{i,zz} \approx \int_{-\frac{l_{i}}{2}}^{\frac{l_{i}}{2}} 
    \underbrace{\rho}_{\frac{m_{i}}{l_{i}}} x^2 \mathrm{d}x
    = \frac{1}{3} \cdot \frac{m_{i}}{l_{i}} 
    \cdot 
    \left[ 
        \left( \frac{l_{i}}{2} \right)^3 -  \left( -\frac{l_{i}}{2} \right)^3 
    \right]
    = \frac{1}{12} m_{i} l_{i}^{2}
    \Rightarrow
    I_i     
    = 
    \begin{pmatrix}
        0 & 0 & 0 \\
        0 & 0 & 0 \\
        0 & 0 & \frac{1}{12} m_{i} l_{i}^{2}
    \end{pmatrix}
\end{align*}
$$

***

### Coriolis Matrix

Für die kinetischen Energie 
$T(\textbf{q}, \dot{\textbf{q}}) = \frac{1}{2} \dot{\textbf{q}}^T M(\textbf{q}) \dot{\textbf{q}}$ gilt: $(M(q)^T = M(q))$

$$
\frac{1}{2} \dot{\textbf{q}}^T M(\textbf{q}) \dot{\textbf{q}} = \frac{1}{2} \begin{pmatrix} {\color{green}\theta_{1}}' & {\color{red}\theta_{2}}'
\end{pmatrix} \cdot 
\begin{bmatrix} M_{11} & M_{12} \\
M_{21} & M_{22}
\end{bmatrix} \cdot 
\begin{pmatrix} {\color{green}\theta_{1}}' \\
{\color{red}\theta_{2}}'
\end{pmatrix}
= \frac{1}{2} \cdot \left[ M_{11} ({\color{green}\theta_{1}}')^2 +  2 \cdot M_{12} {\color{green}\theta_{1}}' {\color{red}\theta_{2}}'  + M_{22} ({\color{red}\theta_{2}}')^2 \right]
$$

*  Für die partiellen Ableitung $\partial_{q} T$ gilt:

$$
\frac{\partial T}{\partial \textbf{q}} = \begin{bmatrix} \frac{\partial T}{\partial {\color{green}\theta_{1}}} \\ 
\frac{\partial T}{\partial {\color{red}\theta_{2}}} \end{bmatrix} 
=  \begin{bmatrix} \frac{1}{2} \frac{\partial M_{11}}{\partial {\color{green}\theta_{1}}} ({\color{green}\theta_{1}}')^2 + \frac{\partial M_{12}}{\partial {\color{green}\theta_{1}}} {\color{green}\theta_{1}}' {\color{red}\theta_{2}}' + \frac{1}{2} \frac{\partial M_{22}}{\partial {\color{green}\theta_{1}}} (\theta_{2}')^2 \\
 \frac{1}{2} \frac{\partial M_{11}}{\partial {\color{red}\theta_{2}}} (\theta_{1}')^2 + \frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} {\color{green}\theta_{1}}' {\color{red}\theta_{2}}' + \frac{1}{2} \frac{\partial M_{22}}{\partial \theta_2} (\theta_{2}')^{2}
\end{bmatrix}
$$

*  Für die partiellen Ableitung $\partial_{\dot{q}} T$ gilt:

$$
\frac{\partial T}{\partial \dot{\textbf{q}}} = \begin{bmatrix} \frac{\partial T}{\partial {\color{green}\theta_{1}}'} \\ 
\frac{\partial T}{\partial {\color{red}\theta_{2}}'}
\end{bmatrix}
=  \begin{bmatrix} M_{11} {\color{green}\theta_{1}}' + M_{12}  {\color{red}\theta_{2}}' \\
M_{12} {\color{green}\theta_{1}}' + M_{22} {\color{red}\theta_{2}}'
\end{bmatrix}
$$


Für die zeitliche Ableitung von $\partial_{\dot{q}} T$ erhalten wir

*  nach $\theta_{1}'$

$$
\frac{\mathrm{d}}{dt} \frac{\partial T}{\partial {\color{green}\theta_{1}}'} 
= \underbrace{\left[\frac{\partial M_{11}}{\partial {\color{green}\theta_{1}}} {\color{green}\theta_{1}}' + \frac{\partial M_{11}}{\partial {\color{red}\theta_{2}}} {\color{red}\theta_{2}}' \right]}_{\frac{\mathrm{d}}{dt} M_{11}} \cdot {\color{green}\theta_{1}}' + M_{11} {\color{green}\theta_{1}}'' + \underbrace{\left[\frac{\partial M_{12}}{\partial {\color{green}\theta_{1}}} {\color{green}\theta_{1}}' + \frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} {\color{red}\theta_{2}}' \right]}_{\frac{\mathrm{d}}{dt} M_{12}} \cdot {\color{red}\theta_{2}}' + M_{12} {\color{red}\theta_{2}}'' 
$$

$$
\qquad = \frac{\partial M_{11}}{\partial {\color{green}\theta_{1}}} ({\color{green}\theta_{1}}')^2 + \left[\frac{\partial M_{11}}{\partial {\color{red}\theta_{2}}} + \frac{\partial M_{12}}{\partial {\color{green}\theta_{1}} }\right] \cdot {\color{green}\theta_{1}}' {\color{red}\theta_{2}}' + \frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} ({\color{red}\theta_{2}}')^2 + M_{11} \cdot {\color{green}\theta_{1}}'' + M_{12} \cdot {\color{red}\theta_{2}}''
$$


*  nach $\theta_{2}'$

$$
\frac{\mathrm{d}}{dt} \frac{\partial T}{\partial {\color{red}\theta_{2}}'} 
= \underbrace{\left[\frac{\partial M_{12}}{\partial {\color{green}\theta_{1}}} \theta_{1}' + \frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} {\color{red}\theta_{2}}' \right]}_{\frac{\mathrm{d}}{dt} M_{12}} \cdot \theta_{1}' + M_{12} {\color{green}\theta_{1}}'' + \underbrace{\left[\frac{\partial M_{22}}{\partial \theta_{1}} \theta_{1}' + \frac{\partial M_{22}}{\partial {\color{red}\theta_{2}}} {\color{red}\theta_{2}}' \right]}_{\frac{\mathrm{d}}{dt} M_{22}} \cdot {\color{red}\theta_{2}}' + M_{22} {\color{red}\theta_{2}}''
$$

$$
\qquad = \frac{\partial M_{12}}{\partial {\color{green}\theta_{1}}}  (\theta_{1}')^2 + \left[\frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} + \frac{\partial M_{22}}{\partial {\color{green}\theta_{1}} }\right] {\color{green}\theta_{1}}' {\color{red}\theta_{2}}' + \frac{\partial M_{22}}{\partial {\color{red}\theta_{2}}}  ({\color{red}\theta_{2}}')^2 + M_{12} {\color{green}\theta_{1}}'' + M_{22} {\color{red}\theta_{2}}''
$$

*  Zusammenfassend gilt 

$$
\frac{\mathrm{d}}{dt} \frac{\partial T}{\partial {\color{green}\theta_{1}}'}  - \frac{\partial T}{\partial {\color{green}\theta_{1}}}
= \left[ \frac{\partial M_{11}}{\partial {\color{green}\theta_{1}}} - \frac{1}{2}  \frac{\partial M_{11}}{\partial {\color{green}\theta_{1}}} \right] ({\color{green}\theta_{1}}')^2 + \left[ \frac{\partial M_{11}}{\partial {\color{red}\theta_{2}}} + \frac{\partial M_{12}}{\partial {\color{green}\theta_{1}}} -  \frac{\partial M_{12}}{\partial {\color{green}\theta_{1}}} \right] {\color{green}\theta_{1}}' {\color{red}\theta_{2}}' + \left[\frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} - \frac{1}{2} \frac{\partial M_{22}}{\partial {\color{green}\theta_{1}}} \right] ({\color{red}\theta_{2}}')^2 +  M_{11} {\color{green}\theta_{1}}'' + M_{12} {\color{red}\theta_{2}}''
$$

$$
= \underbrace{
	\left[ 
		\frac{1}{2} \frac{\partial M_{11}}{\partial {\color{green}\theta_{1}}} {\color{green}\theta_{1}}'+ \frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} {\color{red}\theta_{2}}'
	\right]
	}_{
	C_{11}} {\color{green}\theta_{1}}' + \underbrace{
	\left[ 
		\frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} {\color{red}\theta_{2}}' - \frac{1}{2} \frac{\partial M_{22}}{\partial {\color{green}\theta_{1}}} {\color{red}\theta_{2}}' \right]
	}_{
		C_{12}
	} 
{\color{red}\theta_{2}}' + M_{11} {\color{green}\theta_{1}}'' + M_{12} {\color{red}\theta_{2}}''
$$



*  Für die kinetische Energie gilt 

$$
\frac{\mathrm{d}}{dt} \frac{\partial T}{\partial {\color{red}\theta_{2}}'} - \frac{\partial T}{\partial {\color{red}\theta_{2}}} =
\left[ 
	\frac{\partial M_{12}}{\partial {\color{green}\theta_{1}}} - \frac{1}{2} \frac{\partial M_{11}}{\partial {\color{red}\theta_{2}}} 
\right] 
({\color{green}\theta_{1}}')^2 + 
\left[ 
	\frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} + \frac{\partial M_{22}}{\partial {\color{green}\theta_{1}}} - \frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}} 
\right] {\color{green}\theta_{1}}' {\color{red}\theta_{2}}' + 
\left[ 
	\frac{\partial M_{22}}{\partial {\color{red}\theta_{2}}} - \frac{1}{2} \frac{\partial M_{22}}{\partial {\color{red}\theta_{2}}} 
\right]  
({\color{red}\theta_{2}}')^2  + M_{12} {\color{green}\theta_{1}}'' + M_{22} {\color{red}\theta_{2}}'' 
$$

$$
= \underbrace{
	\left[ 
		\frac{\partial M_{12}}{\partial {\color{green}\theta_{1}}} {\color{green}\theta_{1}}' - \frac{1}{2} \frac{\partial M_{11}}{\partial {\color{red}\theta_{2}}} {\color{green}\theta_{1}}'
	\right]
	}_{
	C_{21}} {\color{green}\theta_{1}}' + 
\underbrace{
	\left[ 
		\frac{1}{2} \frac{\partial M_{22}}{\partial {\color{red}\theta_{2}}} {\color{red}\theta_{2}}' + \frac{\partial M_{22}}{\partial {\color{green}\theta_{1}}} {\color{green}\theta_{1}}' \right]
	}_{
		C_{22}
	} 
{\color{red}\theta_{2}}' + M_{12} {\color{green}\theta_{1}}'' + M_{22} {\color{red}\theta_{2}}''
$$

*  Für die Einträge der Matrix $C$ gilt

$$
C_{11} = \frac{1}{2}  \underbrace{\frac{\partial M_{11}}{\partial {\color{green}\theta_{1}}} }_{= 0} {\color{green}\theta_{1}}' + \underbrace{\frac{\partial M_{11}}{\partial {\color{red}\theta_{2}}}}_{ =  -2m_2 l_1 a_2 \sin({\color{red}\theta_{2}})} {\color{red}\theta_{2}}' = -2m_2 l_1 a_2 \sin({\color{red}\theta_{2}}) {\color{red}\theta_{2}}'
$$

$$
C_{12} =
\underbrace{\frac{\partial M_{12}}{\partial {\color{red}\theta_{2}}}}_{= - m_2 l_1 a_2 \sin({\color{red}\theta_{2}})} {\color{red}\theta_{2}}' - \frac{1}{2} \underbrace{\frac{\partial M_{22}}{\partial {\color{green}\theta_{1}}}}_{ = 0} {\color{red}\theta_{2}}' =- m_2 l_1 a_2 \sin({\color{red}\theta_{2}}) {\color{red}\theta_{2}}'
$$

$$
C_{21} = \underbrace{\frac{\partial M_{12}}{\partial {\color{green}\theta_{1}}}}_{= 0} {\color{green}\theta_{1}}' - \frac{1}{2} \underbrace{\frac{\partial M_{11}}{\partial {\color{red}\theta_{2}}}}_{= -2m_2 l_1 a_2 \sin({\color{red}\theta_{2}}) } {\color{green}\theta_{1}}' = m_2 l_1 a_2 \sin({\color{red}\theta_{2}}){\color{green}\theta_{1}}'
$$

$$
C_{22} =\frac{1}{2} \underbrace{\frac{\partial M_{22}}{\partial {\color{red}\theta_{2}}}}_{ = 0} {\color{red}\theta_{2}}' + \underbrace{ \frac{\partial M_{22}}{\partial {\color{green}\theta_{1}}}}_{ = 0} {\color{green}\theta_{1}}' = 0
$$

Es gilt somit 

$$
C(\textbf{q}, \dot{\textbf{q}}) \cdot \dot{\textbf{q}} =
\begin{pmatrix}
    -2m_2 l_1 a_2 \sin({\color{red}\theta_{2}}) {\color{red}\theta_{2}}' 
    &
    - m_2 l_1 a_2 \sin({\color{red}\theta_{2}}) {\color{red}\theta_{2}}' 
    \\
    m_2 l_1 a_2 \sin({\color{red}\theta_{2}}){\color{green}\theta_{1}}'
    &
    0
\end{pmatrix}
\begin{pmatrix}
    {\color{green}\theta_{1}}' \\
    {\color{red}\theta_{2}}' 
\end{pmatrix}
$$


***
### Gravitationsvektor

Für die potenzielle Energie $V$ gilt:

$$
V 
= m_1 \cdot g \cdot y_1 + m_2 \cdot g \cdot y_2 
= m_1  g  a_1 \sin({\color{green}\theta_{1}}) + m_2  g \left( l_1 \sin({\color{green}\theta_{1}}) + a_2 \sin({\color{green}\theta_{1}} +{\color{red}\theta_{2}}) \right)
$$

Für die partiellen Ableitungen erhalten wir

$$
G(\textbf{q})=\frac{ \partial V}{\partial \textbf{q} } = \begin{bmatrix} \frac{\partial V}{\partial {\color{green}\theta_{1}}} \\
\frac{\partial V}{\partial {\color{red}\theta_{2}} }
\end{bmatrix}= 
\begin{bmatrix} m_1  g  a_1 \cos({\color{green}\theta_{1}}) + m_2  g \left( l_1 \cos({\color{green}\theta_{1}}) + a_2 \cos({\color{green}\theta_{1}} + {\color{red}\theta_{2}} ) \right) \\
m_2  g \left( l_1 \cos({\color{green}\theta_{1}}) + a_2 \cos({\color{green}\theta_{1}} + {\color{red}\theta_{2}}) \right)
\end{bmatrix}
$$