#include<stdio.h>
#include<stdlib.h>
#include"Nbody.h"
#include"simulation.h"
#include"integrator.h"

int main(){
    
    double x[]={0.0, 1.0, 2.0};
    double y[]={0.0, 1.0, 2.0};
    double mass[]={1.0, 2.0, 3.0};
    double vx[]={1.0, 2.0, 0.0};
    double vy[]={0.0, 1.0, 1.0};
    double ax[]={1.0, 2.0, 0.0};
    double ay[]={0.0, 2.0, 3.0};

    NBody* system=nbody_creat(3);
    system->x=x;
    system->y=y;
    system->mass=mass;
    system->vx=vx;
    system->vy=vy;
    system->ax=ax;
    system->ay=ay;

    simulate(system, euler_explicite_step, 0.0, 20.0, 100);
    simulate(system, euler_implicite_step, 0.0, 20.0, 100);
    simulate(system, RK2_step, 0.0, 20.0, 100);


    nbody_destroy(system);
    return 0;
}