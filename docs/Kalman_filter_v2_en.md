This is an introduction to the Kalman filter. The main objective of this text is to provide context for roboticists to understand, modify, design, and implement a Kalman filter. Additionally, it will serve as a foundation for future explanations covering the **Extended Kalman Filter**, the **Unscented Kalman Filter**, the **Iterated Extended Kalman Filter**, and the **Invariant Extended Kalman Filter**. To begin, we will present a brief introduction using a set of practical examples. We tried to keep the mathematical notation as friendly as possible, sacrificing some rigor in favor of clarity.

# Introduction

When performing a physical experiment, we know that there are measurement errors and uncertainties. These prevent us from validating a physical law with a single measurement. An alternative to deal with these uncertainties is to take multiple measurements of the variables of interest and then calculate an average.

## Pendulum Example

Suppose we want to estimate the value of gravity by measuring the oscillation time of a pendulum. For this, we model the physics involved and arrive at the following expression:

$$
T=2\pi\sqrt{\frac{L}{g}} \rightarrow g=\frac{4\pi^2 L}{T^2},
$$

where $L$ is the length of the string and $T$ is the time the pendulum takes to complete one cycle (back and forth). If we measure the period only once with a manual stopwatch, the human reaction error will introduce a large uncertainty in the final calculation of $g$. To minimize this error, the standard solution is to take multiple measurements of $T$, sum all the values, and divide them by the total number of measurements. This statistical average is highly effective when the value we want to estimate is constant. At the same time, there are other effects to consider, such as the length of the string, numerical errors for very small values of $T$, and ensuring that the modeling hypotheses are met when performing the experiment.

## One-dimensional (1D) Robot Example

Suppose we have a robot that moves along a straight line. To move it, we give it velocity commands $v$. This velocity can be positive for movement in one direction, or negative for the opposite direction. The physics involved in this example is as follows:

$$
x_{k+1|k}=x_{k|k}+\Delta t \cdot v_k \quad  \quad (1)
$$

Where $x_{k|k}$ represents the estimated position of the robot at the current time step $k$, $x_{k+1|k}$ is the prediction of the position at time step $k+1$ using information from time $k$, $v_k$ is the constant velocity applied during that period, and $\Delta t$ is the time elapsed between $k$ and $k+1$. This equation allows us to _calculate_ or _estimate_ the robot's position starting from an initial condition $x_0$, the value of $\Delta t$, and all the executed velocity values $v_0,v_1,\ldots,v_{N}$.

However, just like the human reaction error in the pendulum, in the real world, the robot's actuators are not perfect. If we command a velocity $v$ of $1.0\,m/s$, the robot might move at $0.98\,m/s$ due to friction with the ground, wheel slippage, changes in the wheel radius, battery power fluctuations, or external disturbances on the robot's position, such as wind. Since the equation calculates the current position based on the previous position, any small error or disturbance in the velocity will accumulate and integrate with each cycle. As time passes, the position calculated by our mathematical model will inevitably drift away from the vehicle's real position in physical space.

One way to correct this difference is to use a sensor that gives us extra information. This could be a speedometer, a wheel *encoder*, or a laser sensor that measures the distance between the robot and an object. With this, we could perform a _measurement_ and _correct_ the estimated position of the robot. Let's assume we have an *encoder* on the robot, such that the equation relating the robot's position to the measured value $z_k$ is:

$$
z_{k} = \frac{1}{R}x_{k} \quad  \quad (2)
$$

where $R$ is the radius of the robot's wheels and $z_k$ is the angular position of the wheels measured in radians. In this way, we can compare the measured value $z_{k+1}$ with the value the sensor would have if it were at the estimated position, that is $\hat{z}_{k+1}=\frac{1}{R}x_{k+1|k}$.

For this educational example, we are going to estimate the state from the inverse measurement, resulting in $\hat{x}_{meas, k+1} = R \cdot z_{k+1}$. Then, to have a better estimation of the robot's position, we can calculate an average between the model estimation (prediction) and the estimation using the sensor data:

$$
x_{k+1|k+1}=\frac{1}{2}\left(x_{k+1|k}+\hat{x}_{meas, k+1}\right)
$$

However, what happens if the estimated state from the measurement $\hat{x}_{meas, k+1}$ has less error than the one obtained using Eq. (1)? This means our new estimation $x_{k+1|k+1}$ can be improved by giving more weight to the measurement. To obtain the value of $x_{k+1|k+1}$ with the lowest possible error, we must perform a weighted average. That is, we must assign a weight factor to each value depending on how much confidence we have in its respective source of information. This can be expressed using a parameter $K$:

$$
x_{k+1|k+1} = (1 - K) x_{k+1|k} + K \hat{x}_{meas, k+1}
$$

Rearranging the terms, we obtain the following expression (classic correction form):

$$
x_{k+1|k+1} = x_{k+1|k} + K (\hat{x}_{meas, k+1} - x_{k+1|k})
$$

To determine the exact and optimal value of $K$ so that the uncertainty in the estimated state is minimal, it is necessary to know the average of the squared errors committed when estimating the position using Eq. (1) and, on the other hand, the same parameter when using Eq. (2). These averages of squared errors are known as _variance_, and the notation is $\sigma^2$. The parameter $\sigma$ is called the _standard deviation_.

Then, with the variance values of the model $\sigma_{m}^2$ and the _estimate_ from the measurement $\sigma_{e}^2$, we obtain the parameter $K$ as follows:

$$
K = \frac{\sigma_{m}^2}{\sigma_{m}^2 + \sigma_{e}^2}
$$

It is worth clarifying that normally the value of $\sigma_{e}^2$ is assumed to be constant, but the value of $\sigma_{m}^2$ varies between time steps. This happens because if we now use the value of $x_{k+1|k+1}$ to obtain the value of $x_{k+2|k+1}$, the latter is affected by the uncertainty in the calculation of $x_{k+1|k+1}$ and by the uncertainty of the motion model. Indeed, the new value of the uncertainty will be:

$$
\sigma_{m,k+1|k+1}^2 = (1 - K) \sigma_{m,k+1|k}^2
$$

Once this optimal estimate and its respective variance are calculated, the cycle moves to the next time step. To predict the future state $x_{k+2|k+1}$, we use the kinematic model from Eq. (1) again, starting from $x_{k+1|k+1}$. However, the uncertainty of this new prediction will be different, because moving the robot during a new $\Delta t$ introduces new error into the system due to physical factors not perfectly modeled. Therefore, the variance of the model for time $k+2$ propagates as follows:

$$
\sigma_{m, k+2|k+1}^2 = \sigma_{m,k+1|k+1}^2 + \sigma_{Q}^2
$$

where $\sigma_{Q}^2$ represents the process noise variance, that is, the net amount of uncertainty that the intrinsic dynamics of the system add in each integration step.

