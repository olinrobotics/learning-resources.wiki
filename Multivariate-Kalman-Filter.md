# Overview

On a high level, multivariate Kalman filters work similarly to one dimensional Kalman filters. Both require an established system model, and then run through these steps:

WHAT IF I HAD A DIAGRAM

- prior
-- predict (u)
- prediction
-- update (z)
- posterior
-- back to the beginning!

However, this is not as simple as it sounds. Now that we're working with multiple variables, we're straying away from the more direct "multiplying gaussians" approach to math and discretizing the system using linear algebra. Everything is matrices, many of which we have to design ourselves according to what we want to put in and get out of the system. We'll go through the steps we took to set up our specific multivariate Kalman filter, but for more general information you should, as always, [read this book](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python).

# Designing the Model
## Choosing state variables
We decided to expand on our previous Kalman filter by adding velocity as a state variable, while still working with one dimensional movement. This means we now have two state variables, position and velocity, contained in the colorful x vector below:

![](https://github.com/olinrobotics/learning-resources/blob/kalman/kalman_filter/images/xvector.png)


