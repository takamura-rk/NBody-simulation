#include"integrator.h"
#include<stdio.h>
#include<stdlib.h>
#include<math.h>



void euler_explicite_step(NBody* system, double dt){
    if(!system || dt<=0.0) return;

    for(int i=0; i<system->N_part; i++){
        system->x[i]=system->x[i]+dt*system->vx[i];
        system->y[i]=system->y[i]+dt*system->vy[i];
        system->vx[i]=system->vx[i] + dt * system->ax[i];
        system->vy[i]=system->vy[i] + dt * system->ay[i];
    }
        
}

void euler_implicite_step(NBody* system, double dt){
    if(!system || dt<=0.0) return;
    int N=system->N_part;

    double* x0=malloc(N*sizeof(double));
    double* y0=malloc(N*sizeof(double));
    if(!x0 || !y0){
        free(x0);
        free(y0);
        return;
    }
    
    for(int i=0; i<system->N_part; i++){
        x0[i]=system->x[i]+system->vx[i]*dt;
        y0[i]=system->y[i]+system->vy[i]*dt;
        system->x[i]=x0[i];
        system->y[i]=y0[i];
    }

    for(int j=0; j<Iter_max; j++){
        compute_acceleration(system);
        double err=0.0;
        for(int i=0; i<N; i++){
            double xk= x0[i]+system->ax[i]*dt*dt;
            double yk= y0[i]+system->ay[i]*dt*dt;
            double e = hypot(xk - system->x[i], yk - system->y[i]);
            if(e>err) err = e;
            system->x[i]=xk;
            system->y[i]=yk;

        }
        if(err<TOL) break;
    }

    compute_acceleration(system);
    for(int i=0; i<N; i++){
        system->vx[i]=system->vx[i] + dt * system->ax[i];
        system->vy[i]=system->vy[i] + dt * system->ay[i];
    }

    free(x0);
    free(y0);
}

void RK2_step(NBody* system, double dt){
    if(!system||dt<=0.0) return;
    int N=system->N_part;
    double* k1x=malloc(sizeof(double)*N);
    double* k1vx=malloc(sizeof(double)*N);
    double* k1y=malloc(sizeof(double)*N);
    double* k1vy=malloc(sizeof(double)*N);
    double* x0=malloc(N*sizeof(double));
    double* y0=malloc(N*sizeof(double));
    
    if(!k1x || !k1vx || !k1y || !k1vy ||!x0 ||!y0){
        free(k1x);
        free(k1vx);
        free(k1y);
        free(k1vy);
        free(x0);
        free(y0);
        return;
    }
    compute_acceleration(system);
    for(int i=0; i<N; i++){
        k1x[i]=system->vx[i];
        k1vx[i]=system->ax[i];
        k1y[i]=system->vy[i];
        k1vy[i]=system->ay[i];
    }

    for(int i=0; i<N; i++){
        x0[i] = system->x[i];
        y0[i] = system->y[i];
        system->x[i] = x0[i] + 0.5*dt*k1x[i];
        system->y[i] = y0[i] + 0.5*dt*k1y[i];
    }

    compute_acceleration(system);
    for(int i=0; i<N; i++){
        
        double k2x=k1x[i]+0.5*dt*k1vx[i];
        double k2y=k1y[i]+0.5*dt*k1vy[i];

        system->x[i]= x0[i] + dt*k2x;
        system->y[i]= y0[i] + dt*k2y;
        system->vx[i] += dt*system->ax[i];      
        system->vy[i] += dt*system->ay[i];
    }
    free(k1x); free(k1y);
    free(k1vx); free(k1vy);
    free(x0); free(y0);
}