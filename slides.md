---
marp: true
theme: uncover
paginate: true
class: invert
math: mathjax
---
# Knowing what way is up
##### Benchmarking Attitude estimation for Lobo

---
## Who am I and what do I do here?

- My name is Aarav Sibbal.
- I'm the project co-ordinator for the flight controller team.
- The point of this team is to better our understanding of the underlying system that BBUAV uses. For example: ArduPilot or PixHawk. 
---
## What is Lobo?
- Lobo is basically the name of the flight controller. 
- We are building this from scratch on an STM32 H7.
- Our scope for V1 is:
    1. The drone should be able to keep itself stable
    2. It should be able to recieve commands and act on it. 
    3. We want to make it reliable and safe to use for a fixed wing drone. 
---
## What is this presentation about?
- In this presentation, my goal are the following:
1. To help you understand what state estimation is.
2. To tell you a bit about the different algorithms that do state estimation. 
3. Tell you about how we are planning to test these, with some of the results. 
---
## What is "State estimation"?

- When a drone starts there is a gyrometer which measured the rate of change in a drone within a $\Delta t$.
- This is useful because with that we can get our orientation. 
- But there is a problem with this plan, which is the gyrometer is known to drift overtime, which means that our drone will perform worse and worse as time goes on. :(
---
## So how to fix this?
- The accelerometer comes to the rescue. 
- accelerometer can measure 2 axis which are pitch and roll without drifting. 
- So this means that we can use the accelerometer to correct at least 2 axis for our drone!
- The process of fusing this specific sensor data to estimate where you drone is, is called state estimation.

### yay?
---
## :(
- Unfortunately, it is not that simple, all state estimation algorithms which are also called filters. Require your accelerometer to be stable so that it can measure gravity. 
- Because once you know where down is you can figure out where up is and so on. 
- But in the context of drones there is too much noise and movement, so as long as we only have those 2 sensors, there is only so much we can do.

---
## Algorithms!
- There are a lot of different algorithms that can do this, each with their own drawbacks and benefits and I'll briefly go over some that we considered. 
---
## 1. (Extended) Kalman filter
- This is the gold standard for state estimation.
- This is in fact so good that there are research papers who measure improvements in algorithms based on EKF
- Its primary drawback is its complexity, because it requires a lot of sensors and compute. 
---
## 2. Mahony and Madgwick
- These are usually used in GPS-denied environments. 
- They can with with the only 2 sensors we have!
- They are used on real world drones as well usually with some modifaction on them to make them perform better. 
- They don't really require a lot of compute
---
## 3. VQF (Versatile Quaternion Filter)
- This is a newer algorithm, it came out 3 years ago, in a research paper. 
- This has never been used in drones before. 
- But with the on ground testing they did, it performed 5-6 times better than the algorithms within it's class which are Mahony and Madgwick.
---
## So where do we even begin testing these?
---
## Datasets
- We are using 4 different types of datasets each with their own benifits and drawbacks, I won't describe each of them in detail but here is a table which us an idea of why this many. 
---
|Datasets|BROAD|ALFA|EuRoC|SITL|
|--------|:-:|:-:|:-:|:-:|
|Ground Truth|$\checkmark$|$\times$|$\checkmark$|$\checkmark$|
|Real Data|$\checkmark$|$\checkmark$|$\checkmark$|$\times$|
|Drone|$\times$|$\checkmark$|$\checkmark$|$\checkmark$|
|Sample Rate|:)|:(|:\||:)|
---
## What do we do with all this information
- So what I want to do is test the performance of these filters across all these datasets to get a bigger picture. 
- The datasets provide us with raw IMU data and a reference. 
- We calculate RMSE on that through out the trial.
$RMSE = \sqrt{\frac{\sum (err_{i})^2}{i}}$
---
## But what about tuning?
- Each of these algorithms can be tuned as well, and each dataset has it's own IMU and thus needs it's own tuning. 
- So we do a logarithmic sweep across a bunch of tuning values. 
### What it looks like
$\beta (0.001, 0.005, 0.01, 0.05, 0.1, 0.5, 1, 2, 5, 10)$

---
## How do we analyse this?
There are 2 basic ways to analyse this:
1. I can get the RMSE average that these tuning values have across all those trials and see which tuning values perform the best: This gives us the real world approximation on how it will perform. 
2. I can take the minimum of all these tuning values in each trial and take the average of that value across all those trials: This gives us a cieling on how good it can perform.
---
## What I have today
- Right now I have only tested Mahony on broad. 
- Most of my time was spent of building this testing framework and this testing strategy. 
- There was another issue that I was having by using all these different datasets, which is not one of them is in same format as the other. 
- So instead of building a translation layer for each of those formats in my framework. 
---
## .zoro

- This is a file format that I built my program only takes this in, it is predictable and does exactly what I need, and I let AI do the translation for me in python with little scripts. 
---
## Results
---
## What's next?
- now that I've made the base of this testing framework I can test all these algorithms and the changes that we can considering as well. 
- In total we are considering 2 changes on these 3 algorithms, so it will be about 12 

0. to be continued
1. Luffy: meat
2. zoro: nothing happened
3. nami: tnagernies
4. ussop: sniper
5. sanji: cook
6. chopper: stethoscope
7. robin: archeologist
8. franky: cyborg
9. brook: voilin
10. jinbe: fire truck
