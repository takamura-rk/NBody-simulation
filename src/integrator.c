#include"integrator.h"
#include<stdio.h>
#include<stdlib.h>
#include<math.h>



void euler_explicite_step(NBody* system, double dt){
    if(!system || dt<=0.0) {
        fprintf(stderr, "There is a problem in the parameters\n");
        return ;
    }
    compute_acceleration(system);
    for(int i=0; i<system->N_part; i++){
        system->x[i]=system->x[i]+dt*system->vx[i];
        system->y[i]=system->y[i]+dt*system->vy[i];
        system->vx[i]=system->vx[i] + dt * system->ax[i];
        system->vy[i]=system->vy[i] + dt * system->ay[i];
    }
        
}

void euler_symplectic_step(NBody*system, double dt){
    if(!system || dt<=0.0){
        fprintf(stderr, "There is a problem in the parameters\n");
        return ;
    }
    compute_acceleration(system);
    for(int i=0; i<system->N_part; i++){
        system->vx[i]=system->vx[i]+dt*system->ax[i];
        system->vy[i]=system->vy[i]+dt*system->ay[i];
        system->x[i]=system->x[i]+dt*system->vx[i];
        system->y[i]=system->y[i]+dt*system->vy[i];
    }
}

void euler_implicite_step(NBody* system, double dt){
    if(!system || dt<=0.0) {
        fprintf(stderr, "There is a problem in the parameters\n");
        return ;
    }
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

void leapfrog_step(NBody* system, double dt){
    if(!system || dt<=0.0) {
        fprintf(stderr, "There is a problem in the parameters\n");
        return ;
    }
    int N=system->N_part;


    for(int i=0; i<N; i++){
        system->vx[i]+=dt*0.5*system->ax[i];
        system->vy[i]+=dt*0.5*system->ay[i];
        system->x[i]+=system->vx[i]*dt;
        system->y[i]+=system->vy[i]*dt;
    }

    compute_acceleration(system);
    for(int i =0; i<N; i++){
        system->vx[i]+=dt*0.5*system->ax[i];
        system->vy[i]+=dt*0.5*system->ay[i];
    }
}

void RK2_step(NBody* system, double dt){
    if(!system||dt<=0.0) {
        fprintf(stderr, "There is a problem in the parameters\n");
        return ;
    }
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

void RK4_step(NBody* system, double dt){
    if(!system || dt<=0.0){
        fprintf(stderr, "There is a problem in the parameters\n");
        return ;
    }
    int N=system->N_part;
    double* k1x=malloc(sizeof(double)*N);
    double* k1vx=malloc(sizeof(double)*N);
    double* k1y=malloc(sizeof(double)*N);
    double* k1vy=malloc(sizeof(double)*N);
    double* k2x=malloc(sizeof(double)*N);
    double* k2vx=malloc(sizeof(double)*N);
    double* k2y=malloc(sizeof(double)*N);
    double* k2vy=malloc(sizeof(double)*N);
    double* k3x=malloc(sizeof(double)*N);
    double* k3vx=malloc(sizeof(double)*N);
    double* k3y=malloc(sizeof(double)*N);
    double* k3vy=malloc(sizeof(double)*N);
    double* k4x=malloc(sizeof(double)*N);
    double* k4vx=malloc(sizeof(double)*N);
    double* k4y=malloc(sizeof(double)*N);
    double* k4vy=malloc(sizeof(double)*N);

    double* x0=malloc(sizeof(double)*N);
    double* y0=malloc(sizeof(double)*N);

    if( !k1x || !k1vx || !k1y || !k1vy ||
        !k2x || !k2vx || !k2y || !k2vy ||
        !k3x || !k3vx || !k3y || !k3vy ||
        !k4x || !k4vx || !k4y || !k4vy ||
        !x0 || !y0 ){   
            free(k1x); free(k1vx); free(k1y); free(k1vy);
            free(k2x); free(k2vx); free(k2y); free(k2vy);
            free(k3x); free(k3vx); free(k3y); free(k3vy);
            free(k4x); free(k4vx); free(k4y); free(k4vy);
            free(x0); free(y0);
            fprintf(stderr, "Error during the allocation of memory.\n");
            return ;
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
        compute_acceleration(system);              // en x0 + dt/2*k1
    for(int i=0; i<N; i++){
        k2x[i]  = system->vx[i] + 0.5*dt*k1vx[i];
        k2y[i]  = system->vy[i] + 0.5*dt*k1vy[i];
        k2vx[i] = system->ax[i];
        k2vy[i] = system->ay[i];
    }

    for(int i=0; i<N; i++){
        system->x[i] = x0[i] + 0.5*dt*k2x[i];
        system->y[i] = y0[i] + 0.5*dt*k2y[i];
    }
    compute_acceleration(system);              // en x0 + dt/2*k2
    for(int i=0; i<N; i++){
        k3x[i]  = system->vx[i] + 0.5*dt*k2vx[i];
        k3y[i]  = system->vy[i] + 0.5*dt*k2vy[i];
        k3vx[i] = system->ax[i];
        k3vy[i] = system->ay[i];
    }

    for(int i=0; i<N; i++){
        system->x[i] = x0[i] + dt*k3x[i];
        system->y[i] = y0[i] + dt*k3y[i];
    }
    compute_acceleration(system);              // en x0 + dt*k3
    for(int i=0; i<N; i++){
        k4x[i]  = system->vx[i] + dt*k3vx[i];
        k4y[i]  = system->vy[i] + dt*k3vy[i];
        k4vx[i] = system->ax[i];
        k4vy[i] = system->ay[i];
    }

    for(int i=0; i<N; i++){
        system->x[i] = x0[i] + dt/6.0*(k1x[i]+2*k2x[i]+2*k3x[i]+k4x[i]);
        system->y[i] = y0[i] + dt/6.0*(k1y[i]+2*k2y[i]+2*k3y[i]+k4y[i]);
        system->vx[i] += dt/6.0*(k1vx[i]+2*k2vx[i]+2*k3vx[i]+k4vx[i]);
        system->vy[i] += dt/6.0*(k1vy[i]+2*k2vy[i]+2*k3vy[i]+k4vy[i]);
    }

    free(k1x); free(k1vx); free(k1y); free(k1vy);
    free(k2x); free(k2vx); free(k2y); free(k2vy);
    free(k3x); free(k3vx); free(k3y); free(k3vy);
    free(k4x); free(k4vx); free(k4y); free(k4vy);
            free(x0); free(y0);

}