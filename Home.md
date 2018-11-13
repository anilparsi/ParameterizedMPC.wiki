# Introduction
In model predictive control (MPC), we solve the following optimization problem at each time step
![original problem](http://mathurl.com/y9ynemqs.png)  
where ![x0](http://mathurl.com/232uu9z.png) is the initial state of the system. 
In the standard MPC approach, we truncate the prediction horizon to obtain a finite&#8209;dimensional optimization problem. 

In the proposed parameterized MPC approach, we approximate the state and input trajectories with basis functions as  
![approximation](http://mathurl.com/y83tkq5x.png)  
where ![etas](http://mathurl.com/yaa45s3v.png) are the parameter vectors. For asymptotically stable systems, the optimization problem can be reduced to  
![reduced problem](http://mathurl.com/yb9bgb7q.png)  
where ![t_star](http://mathurl.com/y88v5ahc.png) is a finite value. The value of ![t_star](http://mathurl.com/y88v5ahc.png) can be calculated using the maximum output admissible set (MOAS) for the reduced system. 

***
# Example
This example shows how to use this toolbox to solve MPC problems for a linear time-invariant (LTI) system. Consider a quadruple integrator with the following MPC parameters