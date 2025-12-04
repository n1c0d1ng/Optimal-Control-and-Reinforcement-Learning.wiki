##  Inhaltsverzeichnis

- [Hamilton-Jacobi-Bellmann Gleichung](#hamilton-jacobi-bellmann-gleichung)
- [Minimumprinzip](#hamilton-jacobi-bellmann-gleichung)
- [Linear-Quadratische-Probleme](#linear-quadratische-probleme)
- [Gradientenverfahren](#hamilton-jacobi-bellmann-gleichung)


***

Seien $t_0<t_f$ feste Zeiten und 

$$
\begin{align*}
\Phi &: \mathbb{R}^{n_{x}} \to \mathbb{R}, \\
L &: [t_0,t_f] \times \mathbb{R}^{n_{x}}  \to \mathbb{R},  \\
f &: [t_0,t_f] \times \mathbb{R}^{n_{x}} \times \mathbb{R}^{n_{u}} \to \mathbb{R}^{n_{x}}
\end{align*}
$$

hinreichend glatte Funktionen und $\mathcal{U} \subset \mathbb{R}^{n_{u}}$ eine abgeschlossene konvexe nichtleere Menge. 

$$
\min_{u} \int_{t_0}^{t_f} L(t,x(t),u(t)) dt + \Phi(x(t_f))
$$

mit x \in W_{1,\infty}^{n_{x}}([t_0,t_f]), u \in L_{\infty}^{n_{u}}([t_0,t_f])$ und 

$$
\dot{x}(t) = f(t,x(t),u(t)), \quad x(t_0) = x_0, \quad u(t) \in \mathcal{U} \text{ a.e. } t \in [t_0,t_f]
$$

##  Hamilton-Jacobi-Bellmann Gleichung

Wir betrachten ein Steuerungsproblem und definieren die Value-Function $V$ mittels

$$
V(x(t),{\color{red}t}) := \min_{u} \int_{{\color{red}t}}^{t_f} L(s,x(s),u(s)) ds + \Phi(x(t_f)) 
$$

Die Value-Function erfüllt

$$
0 = \frac{\partial V(x, t)}{\partial t} + \min_{u} \left[ L(t,x, u) + \frac{\partial V(x,t)}{\partial x} \cdot f(t,x,u) \right], \quad x \in \mathbb{R}^n, \, t_0 \leq t \leq t_f
$$

mit den Randbedingungen

$$
V(x, {\color{blue}t_f}) = \Phi(x({\color{blue}t_f})) \quad V(x, t_0) = \min_u \int_{t_0}^{t_f} L(t,x(t),u(t)) dt + \Phi(x(t_f)) 
$$


Die Value-Function $V(x,t)$ beschreibt die minimalen Kosten von Zustand $x$ zum Endzeitpunkt $t_f$.  Für $s \in [t,t_f]$ gilt

*  Systemdynamik $\dot{x}(s) = f(x(s), u(s))$
*  Kostenfunktional $J(u) = \int_t^{t_f} L(s,x(s),u(s)) ds + \Phi(x(t_f))$

> Angenommen, wir wechseln zum Zeitpunkt $t+h$ zu einer optimalen Steuerung, dann gilt für unser Zielfunktional 
> 
> $$
> J(u) = \int_{t}^{t+h} L(s,x(s),u(s)) ds + \int_{t+h}^{t_f} L(s,x(s),u(s)) ds + \Phi(x(t_f)) = \int_{t}^{t+h} L(s,x(s),u(s)) ds + V(x(t+h),t+h)
> $$
> 
> Da $V(x(t), t)$ die minimalen Kosten vom Zustand $x$ zur Zeit $t$ angibt, gilt:
> 
> $$
> V(x(t),t)  \leq \int_{t}^{t+h} L(s,x(s),u(s)) ds + V(x(t+h),t+h) \Rightarrow 0 \leq \int_{t}^{t+h} L(s,x(s),u(s)) ds + V(x(t+h),t+h) - V(x(t),t) 
> $$
> 
> Im Grenzübergang $h \to 0$ erhalten wir
> 
> $$
> 0 \leq \lim_{h \to 0}  \frac{1}{h}  \int_{t}^{t+h} L(s,x(s),u(s)) ds + \lim_{h \to 0} \frac{ V(x(t+h),t+h) - V(x,t) }{h} = L(t,x(t),u(t)) + \underbrace{\frac{\partial V}{\partial t}  + \frac{\partial V}{\partial x} \cdot x'(t)}_{\frac{\mathrm{d}}{dt} V(x(t),t)} 
> $$
> 
> Systemdynamik $\dot{x} = f(t,x,u)$ und Minimierung bezüglich $u$ liefert die Gleichheit
> 
> $$
> 0 = \frac{\partial V}{\partial t} + \min_{u} \left[L(t,x(t),u(t)) +  \frac{\partial V}{\partial x} \cdot f(t,x(t), u(t)) \right] = \frac{\partial V}{\partial t} + \textsf{H}\left(t,x(t) , \frac{\partial V}{\partial x}(t,x(t)) \right)
> $$

##  Minimumprinzip

Die Lösung des optimalen Steuerungsproblem erfüllt das folgende System von ODEs:

$$
p'(t) = - \nabla_x H, \quad x'(t) = f(t,x,u), \quad \nabla_u H(t,x,u) = 0 , \quad  H[t] := \left[ L(t,x,u)+ p(t,x)f(t,x,u) \right]
$$

> Berechnung der totalen Ableitung der Value-Function $V$ entlang der Charakteristik $x(t)$:
> 
> $$
> \frac{dV}{dt} = {\color{blue}\frac{\partial V}{\partial x}} \frac{dx}{dt} +  {\color{purple}\frac{\partial V}{\partial t}} = {\color{blue}p(x,t)} \cdot x'(t) {\color{purple}- H\left( t,x , \frac{\partial V}{\partial x} \right)} 
> $$
> 
> Berechnung der totalen Ableitung von $p = V_x$:
> 
> $$
> \frac{dp}{dt} = \frac{\mathrm{d}}{dt} \left( \frac{\partial V}{\partial x} \right) =  \frac{\partial^2 V}{\partial x^2} \cdot x'(t) + {\color{red}\frac{\partial V}{\partial x \partial t}}
> $$
> 
> Differenzieren der HJB bezüglich $x$ liefert
> 
> $$
> 0 = \frac{\mathrm{d}}{dx} \left[ \frac{\partial V}{\partial t} + H\left(t,x, {\color{orange}\frac{\partial V}{\partial x}} \right) \right] = {\color{red}\frac{\partial V}{\partial t \partial x}} + \frac{\partial H}{\partial x} + \frac{\partial H}{\partial {\color{orange}p}} \cdot \frac{\partial^2 V}{\partial x^2} \Rightarrow {\color{red}\frac{\partial V}{\partial t \partial x}} = \left(- \frac{\partial H}{\partial x} - \frac{\partial H}{\partial p} \cdot \frac{\partial^2 V}{\partial x^2} \right)
> $$
> 
> Einsetzen der Gleichung liefert:
> 
> $$
> \frac{dp}{dt} =  \frac{\partial^2 V}{\partial x^2} \cdot x'(t) + \left(- \frac{\partial H}{\partial x} - \frac{\partial H}{\partial p} \cdot \frac{\partial^2 V}{\partial x^2} \right)
> = \frac{\partial^2 V}{\partial x^2} \cdot {\color{green}\left(x'(t) - \frac{\partial H}{\partial p} \right)} - \frac{\partial H}{\partial x} \Rightarrow \frac{dp}{dt} = - \frac{\partial H}{\partial x}
> $$
> 
> Wobei wir ${\color{green}H_p = f}$ setzen und damit die Systemdynamik $x'(t) = f(t,x,u)$ erhalten.


##  Linear-Quadratische-Probleme

##  Gradientenverfahren