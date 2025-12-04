##  Inhaltsverzeichnis

- [Hamilton-Jacobi-Bellmann Gleichung](#hamilton-jacobi-bellmann-gleichung)
- [Minimumprinzip](#hamilton-jacobi-bellmann-gleichung)
- [Linear-Quadratische-Probleme](#linear-quadratische-probleme)
- [Gradientenverfahren](#hamilton-jacobi-bellmann-gleichung)

 Seien $t_0<t_f$ feste Zeiten und 

$$
    \begin{align*}
        \Phi &: \mathbb{R}^{n_{\bm{x}}} \to \mathbb{R}, \\
        L &: [t_0,t_f] \times \mathbb{R}^{n_{\bm{x}}}  \to \mathbb{R},  \\
        f &: [t_0,t_f] \times \mathbb{R}^{n_{\bm{x}}} \times \mathbb{R}^{n_{\bm{u}}} 
        \to \mathbb{R}^{n_{\bm{x}}}
    \end{align*}
$$

hinreichend glatte Funktionen und $\mathcal{U} \subset \mathbb{R}^{n_{\bm{u}}}$ eine abgeschlossene konvexe nichtleere Menge. 

$$
    \begin{align*}
        \min_{\bm{u}} \int_{t_0}^{t_f} L(t,\bm{x}(t),\bm{u}(t)) \dt + \Phi(\bm{x}(t_f))
    \end{align*}
$$

mit $\bm{x} \in W_{1,\infty}^{n_{\bm{x}}}([t_0,t_f]), \bm{u} \in L_{\infty}^{n_{\bm{u}}}([t_0,t_f])$ und 

$$
\dot{\bm{x}}(t) = f(t,\bm{x}(t),\bm{u}(t)), \quad \bm{x}(t_0) = \bm{x}_0, \quad \bm{u}(t) \in \mathcal{U} \text{ f.ü. } t \in [t_0,t_f]
$$

##  Hamilton-Jacobi-Bellmann Gleichung

Wir betrachten ein Steuerungsproblem und definieren die Value-Function $V$ mittels

$$
V(x(t),\dunkelgelb{t}) := \min_{\dunkelrot{u}} \int_{\dunkelgelb{t}}^{t_f} L(s,x(s),\dunkelrot{u}(s)) \ds + \Phi(x(t_f)) 
$$

Die Value-Function erfüllt

$$
\begin{align*}
0 = \frac{\partial V(x, t)}{\partial t} + \min_{u} \left[ L(t,x, u) + \frac{\partial V(x,t)}{\partial x} \cdot f(t,x,u) \right], \quad x \in \mathbb{R}^n, \, t_0 \leq t \leq t_f
\end{align*}
$$

mit den Randbedingungen

$$
\begin{align*}
V(x, \lila{t_f}) = \Phi(x(\lila{t_f})) \quad V(x, \dunkelgelb{t_0} ) = \min_u \int_{\dunkelgelb{t_0}}^{t_f} L(t,x(t),u(t)) \dt + \Phi(x(t_f)) 
\end{align*}
$$


Die Value-Function $V(x,t)$ beschreibt die minimalen Kosten von Zustand $x$ zum Endzeitpunkt $t_f$.  Für $s \in [t,t_f]$ gilt

*  Systemdynamik

$$
\begin{align*}
x'(s) = f(x(s), u(s)), \quad x(t) = x
\end{align*}
$$

*  Kostenfunktional

$$
\begin{align*}
J(u) = \int_t^{t_f} L(s,x(s),u(s)) \ds + \Phi(x(t_f))
\end{align*}
$$

Angenommen, wir wechseln zum Zeitpunkt $t+h$ zu einer optimalen Steuerung, dann gilt für unser Zielfunktional 

$$
J(u) = \int_{t}^{t+h} L(s,x(s),u(s)) \ds + \dunkelrot{\int_{t+h}^{t_f} L(s,x(s),u(s)) \ds + \Phi(x(t_f)) } = \int_{t}^{t+h} L(s,x(s),u(s)) \ds + \dunkelrot{V(x(t+h),t+h)} 
$$

Da $V(x(t), t)$ die minimalen Kosten vom Zustand $x$ zur Zeit $t$ angibt, gilt:

$$
V(x(t),t)  \leq \int_{t}^{t+h} L(s,x(s),u(s)) \ds + \dunkelrot{V(x(t+h),t+h)} 
\Rightarrow 0 \leq \int_{t}^{t+h} L(s,x(s),u(s)) \ds + \dunkelrot{V(x(t+h),t+h)} - V(x(t),t) 
$$

Im Grenzübergang $h \to 0$ erhalten wir

$$
\begin{align*}
0 &\leq \gruen{\lim_{h \to 0}  \frac{1}{h}  \int_{t}^{t+h} L(s,x(s),u(s)) \ds} + \dunkelrot{\lim_{h \to 0} \frac{ V(x(t+h),t+h) - V(x,t) }{h}} \\
&= \gruen{ L(t,x(t),u(t))} + \dunkelrot{\frac{\mathrm{d}}{\dt} V(x(t),t)} \\
&= \gruen{ L(t,x(t),u(t))} + \dunkelrot{\frac{\partial V}{\partial t}  + \frac{\partial V}{\partial x} \cdot x'(t)} \\
&= \gruen{ L(t,x(t),u(t))} + \dunkelrot{\frac{\partial V}{\partial t}  + \frac{\partial V}{\partial x} \cdot f(t,x(t), u(t))}
\end{align*}
$$

Durch Minimierung bezüglich $u$ erhalten wir die Gleichheit und somit

$$
0 = \frac{\partial V}{\partial t} + \orange{\min_{u} \left[L(t,x(t),u(t)) +  \frac{\partial V}{\partial x} \cdot f(t,x(t), u(t))   \right]} = \frac{\partial V}{\partial t} + \orange{\textsf{H}\left(t,x(t) , \frac{\partial V}{\partial x}(t,x(t)) \right)}
$$

##  Minimumprinzip

Berechnung der totalen Ableitung der Value-Function $V$ entlang der Charakteristik $x(t)$:

$$
\frac{dV}{dt} = \blau{\frac{\partial V}{\partial x}} \frac{dx}{dt} + \lila{\frac{\partial V}{\partial t}} = \blau{p(x,t)} \cdot x'(t) \lila{- H\left( t,x , \frac{\partial V}{\partial x} \right)} 
$$

Berechnung der totalen Ableitung von $p = \frac{\partial V}{\partial x}$:

$$
\frac{dp}{dt} = \frac{\mathrm{d}}{\dt} \left( \frac{\partial V}{\partial x} \right) =  \frac{\partial^2 V}{\partial x^2} \cdot x'(t) + \rot{\frac{\partial V}{\partial x \partial t}}
$$

Differenzieren der HJB bezüglich $x$ liefert

$$
0 = \frac{\mathrm{d}}{\dx} \left[ \frac{\partial V}{\partial t} + H\left(t,x, \orange{ \frac{\partial V}{\partial x}} \right) \right] = \rot{\frac{\partial V}{\partial t \partial x}} + \frac{\partial H}{\partial x} + \frac{\partial H}{\partial \orange{p}} \cdot \frac{\partial^2 V}{\partial x^2}
$$

Einsetzen der Gleichung liefert:

$$
\frac{dp}{dt} =  \frac{\partial^2 V}{\partial x^2} \cdot x'(t) + \rot{\left(- \frac{\partial H}{\partial x} - \frac{\partial H}{\partial p} \cdot \frac{\partial^2 V}{\partial x^2} \right)}
= \frac{\partial^2 V}{\partial x^2} \cdot \gruen{\left(x'(t) - \frac{\partial H}{\partial p} \right)} - \frac{\partial H}{\partial x}
$$

Wir erhalten somit die bekannten, notwendigen Optimalitätsbedingungen:

$$
p'(t) = -H_x , \quad x'(t) = f(t,x,u), \quad u = \textsf{argmin} \left[ L(t,x,u)+ p(t,x)f(t,x,u) \right]
$$

##  Linear-Quadratische-Probleme

##  Gradientenverfahren