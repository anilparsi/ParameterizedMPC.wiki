# Introduction
We aim at approximating the following optimization problem

![original problem](http://mathurl.com/yct325fp.png)  

where ![xk](http://mathurl.com/y9g5cbgm.png) is the state, ![uk](http://mathurl.com/y8s3days.png) the input, and ![x0](http://mathurl.com/232uu9z.png) the initial state of the system. The symmetric positive definite matrices ![Q](http://mathurl.com/lzhndgq.png) and ![R](http://mathurl.com/yajnqbx.png) define the running cost, ![A](http://mathurl.com/25htm3r.png) and ![B](http://mathurl.com/32nxjf3.png) the system's dynamics, and ![Cx](http://mathurl.com/y7969jkl.png), ![Cu](http://mathurl.com/y8lvfu5d.png), ![bl](http://mathurl.com/ya6gyv9z.png), and ![bu](http://mathurl.com/y8sxa5w8.png) the constraints. Most MPC control algorithms repeatedly solve an approximation of the above problem subject to changing initial conditions.

In the standard MPC approach, the prediction horizon is truncated for obtaining a finite&#8209;dimensional optimization problem. In contrast, we approximate the state and input trajectories with basis functions as

![approximation](http://mathurl.com/y7ajyzlf.png)

where ![etas](http://mathurl.com/yaa45s3v.png) are the parameter vectors and ![tau](http://mathurl.com/ycahwjxy.png) the basis functions. The basis functions are assumed to satisfy the following equation

![M](http://mathurl.com/y82h7elm.png)

for some stable matrix ![M](http://mathurl.com/ybjnyob.png). The matrix ![M](http://mathurl.com/ybjnyob.png) and the initial condition ![tau0](http://mathurl.com/ydf78o7h.png) fully define the basis functions. As a result, the optimization problem is approximated by

![reduced problem](http://mathurl.com/y8ynqokl.png)

where ![t_star](http://mathurl.com/y88v5ahc.png) is finite. The value of ![t_star](http://mathurl.com/y88v5ahc.png) is related to the maximum output admissible set (MOAS) of a linear system defined by the basis functions and the constraints. The value of ![t_star](http://mathurl.com/y88v5ahc.png) can thus be computed offline. 

The above optimization problem is a standard quadratic program with a finite number of dimensions and constraints. This toolbox implements an active set method to solve the above quadratic program. The toolbox consists of C++ code that runs platform independently and does not depend on external libraries. It is thus well-suited for embedded systems.

# Example
This example shows how to use the toolbox to design a MPC controller for a linear time-invariant system with linear constraints. The toolbox uses a MATLAB interface to set up the problem. The file _main.m_ outlines how to define the system dynamics, design the MPC controller, and perform closed-loop simulations. 

##  Define the optimization problem
We first define our system, its constraints and the running cost in the function _defineSystem_
```
% system matrices in continuous time
Ac = [0,1,0,0;
      0,0,1,0;
      0,0,0,1;
      0,0,0,0];
Bc = [0;0;0;1;];

% state and input constriants
sys.Cxu = [1 0 0 0 0
           0 0 0 0 1];   
sys.b_l = [-.1; -0.5];
sys.b_u = [10; 0.5];

% MPC cost matrices
sys.Q = diag([1 1 1 1]);
sys.R = 0.05;
```
The system represents a quadruple integrator. The first state of the system and the control input have lower and upper bounds. The initial condition and the sampling time for discretization can also be set in the function _defineSystem_.

## Define approximation 
The parameterization of input and state trajectories can be performed using Laguerre basis functions. The functions are defined using a decay rate and the number of basis functions. These can be set in the function _defineApproximation_.
```
% decay rate
apx.alpha = 0.7;               

% number of basis functions
apx.s     = 9;    
```
This fully defines the matrix ![M](http://mathurl.com/ybjnyob.png) and the initial condition ![tau0](http://mathurl.com/ydf78o7h.png) as introduced above.

## Generate maximum output admissible set
The next step is to compute the value of ![t_star](http://mathurl.com/y88v5ahc.png). Finding the exact value of ![t_star](http://mathurl.com/y88v5ahc.png) is computationally intensive. We therefore implemented a branch-and-bound algorithm to obtain an upper bound approximation. The parameters of the algorithm are specified in the function _generateMOAS_, where the absolute tolerance (number of time indices) is specified by the variable _window_. The algorithm requires also an upper bound on ![t_star](http://mathurl.com/y88v5ahc.png), given by the variable _max_size_.
```
% Window size to estimate t_star 
window = 50;

% Maximum value of t_star the algorithm can converge to
max_size = 1600;  
```
Note that if the value of ![t_star](http://mathurl.com/y88v5ahc.png) exceeds _max_size_, the algorithm will terminate early and return _max_size_. In that case, closed-loop stability and recursive feasibility are not guaranteed.

## Generate MPC solver and perform closed-loop simulation
In the next step, we generate the MPC solver. The tolerances and the maximum number of iterations used can be set in the function _generateSolver_. 
```
tolMin  = 1e-9;     % minimum tolerance for constraint check
tolMax  = 1e-5;     % maximum tolerance for constraint check
MAXITER = 50;       % maximum number of iterations of active-set method
```
All the tolerances are absolute. The function initializes the solver with the given settings, and returns a handle to the solver. 

Finally, the closed-loop simulation can be run using the function _simulatepdMPC_, which returns the resulting state and input trajectories. 

# Active set solver
An active set method was developed to solve the above quadratic programming problems. This method is a modification on the standard active set method, and tailored to problems that have a high number of constraints. 

The active set method is implemented in C++. The source code is documented [here](https://anilparsi.github.io/ParameterizedMPC/html/index.html). We also provide a mex-interface in order to run the active set solver through MATLAB. 