## HW 4 Write-Up
### Benji Burkhalter-Castro

#### Bayes Filter Implementation

Implementing the Bayes filter was relatively straightforward. The assignment provided clear commented instructions inside each function, which made it easy to follow the required structure and logic.

Most of the issues I encountered were simply syntactical errors—for example, small mistakes in NumPy array handling or mixing up indices. Once those were fixed, the Bayes filter behaved exactly as expected. 

![Bayes Test Results](assignment1_bayes/Figure_1.png)

---

#### Extended Kalman Filter Implementation

The Extended Kalman Filter (EKF) was significantly more challenging to implement than the Bayes filter. This was mainly due to:
- The nonlinear motion model
- The need to compute Jacobian matrices
- The combination of both prediction and update uncertainty propagation

Even though the commented instructions were extremely helpful, I still struggled a lot with the underlying math. Small mistakes such as ones in the Jacobian or covariance updates can cause the filter to behave unpredictably, so debugging took much longer than with the Bayes filter.

The hardest part of the assignment for me was deriving the motion and measurement Jacobians. I haven’t taken a formal math class in a long time, and I found myself relying heavily on outside resources.

Eventually, I pieced together the proper derivations by breaking the functions down term-by-term and identifying which parts depended on x, y, or $\theta$.

Below are the steps I used to arrive at the correct expressions.

#### Motion Model:

The state is:

$f{x} =
\begin{bmatrix}
x \\
y \\
\theta
\end{bmatrix}
$

The control inputs are:

$u =
\begin{bmatrix}
v \\ \omega
\end{bmatrix}
$

The motion model is:

$
\begin{aligned}
v_{\text{eff}} &= v \cdot \text{vel\_scale}(x,y) \\
x' &= x + v_{\text{eff}}\cos(\theta)\,\Delta t \\
y' &= y + v_{\text{eff}}\sin(\theta)\,\Delta t \\
\theta' &= \theta + \omega_{\text{eff}}\,\Delta t
\end{aligned}
$

To compute the Jacobian $F = \frac{\partial f}{\partial x}$, I broke each equation into components.

Let:

$\text{vel\_scale}(x,y) = s(x,y)$

Then:

$v_{\text{eff}} = v \cdot s(x,y)$

We compute:

$
\frac{\partial v_{\text{eff}}}{\partial x} = v \cdot \frac{\partial s}{\partial x},
\qquad
\frac{\partial v_{\text{eff}}}{\partial y} = v \cdot \frac{\partial s}{\partial y}
$

Derivatives for x'

$x' = x + v_{\text{eff}} \cos\theta \, \Delta t$

So:

$
\begin{aligned}
\frac{\partial x'}{\partial x} &= 1 + \frac{\partial v_{\text{eff}}}{\partial x}\cos\theta\,\Delta t \\
\frac{\partial x'}{\partial y} &= \frac{\partial v_{\text{eff}}}{\partial y}\cos\theta\,\Delta t \\
\frac{\partial x'}{\partial \theta} &= -v_{\text{eff}}\sin\theta\,\Delta t
\end{aligned}
$

Derivatives for y'

$y' = y + v_{\text{eff}} \sin\theta \, \Delta t$

$
\begin{aligned}
\frac{\partial y'}{\partial x} &= \frac{\partial v_{\text{eff}}}{\partial x}\sin\theta\,\Delta t \\
\frac{\partial y'}{\partial y} &= 1 + \frac{\partial v_{\text{eff}}}{\partial y}\sin\theta\,\Delta t \\
\frac{\partial y'}{\partial \theta} &= v_{\text{eff}}\cos\theta\,\Delta t
\end{aligned}
$

Derivative for $\theta'$

The write up simplified the dependency of the angular update, so:

$\theta' = \theta + \omega_{\text{eff}}\Delta t$

Treating $\omega_{\text{eff}}$ as independent of x and y:

$
\frac{\partial \theta'}{\partial x} = 0, \qquad
\frac{\partial \theta'}{\partial y} = 0, \qquad
\frac{\partial \theta'}{\partial \theta} = 1
$

#### Measurement Model

The sensor measures the range to a fixed station $(x_s, y_s)$:

$z = h(x,y) = \sqrt{(x - x_s)^2 + (y - y_s)^2}$

To derive the Jacobian:


$H = \frac{\partial h}{\partial x} =$
$
\begin{bmatrix}
\frac{\partial z}{\partial x} &
\frac{\partial z}{\partial y} &
\frac{\partial z}{\partial \theta}
\end{bmatrix}
$

Derivatives

Let:

$dx = x - x_s,\quad dy = y - y_s,\quad r = \sqrt{dx^2 + dy^2}$

Then:

$
\frac{\partial z}{\partial x} = \frac{dx}{r},\qquad
\frac{\partial z}{\partial y} = \frac{dy}{r},\qquad
\frac{\partial z}{\partial \theta} = 0
$

This produces the measurement Jacobian:

$
H =
\begin{bmatrix}
\frac{dx}{r} & \frac{dy}{r} & 0
\end{bmatrix}
$

Which was given to us in the homework write up. 

#### EKF Performance

During testing, the EKF typically produced positional errors under 0.5 meters, although certain segments of the trajectory occasionally saw larger errors(Just as the write up stated was expected). The heading error also fluctuated but remained reasonably small. This was expected given:
- Only a single range measurement
- Variable terrain velocity scaling
- Uncertainty in both motion and sensing

![EKF PLOT](assignment2_ekf/Figure_2.png)

![EKF PLOT](assignment2_ekf/Figure_3.png)

---

Final Thoughts

Overall, this was a very insightful and well-structured assignment. Even though I had no prior experience with filtering algorithms, the combination of clear instructions within each function and an easy to understand environment made the assignment completely doable as well as educational. I learned a lot about both Bayes Filters and Extended Kalman Filters. Do I understand filters more after this assignment? Absolutely, do I also need to re-learn calculus and linear algebra? yes. 