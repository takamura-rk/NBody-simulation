#include<stdio.h>
#include<stdlib.h>
#include"simulation.h"

void simulate(NBody* system, Integrator solver, double t0, double tn, int step){
    if(!system || step<=0 || !solver || tn<=t0 ) return;
    double dt=(tn-t0)/step;

    for(int i=0; i<step; i++){
        solver(system,dt);
    }
}