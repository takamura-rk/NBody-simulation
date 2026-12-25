#include<unity.h>
#include<stdio.h>
#include<stdlib.h>
#include"Nbody.h"

void test_NBody_creat() {
    NBody* system = nbody_creat(3);

    TEST_ASSERT_NOT_NULL(system);

    TEST_ASSERT_EQUAL(3, system->N_part);

    TEST_ASSERT_NOT_NULL(system->x);
    TEST_ASSERT_NOT_NULL(system->y);
    TEST_ASSERT_NOT_NULL(system->vx);
    TEST_ASSERT_NOT_NULL(system->vy);
    TEST_ASSERT_NOT_NULL(system->mass);

    for (int i = 0; i < system->N_part; i++) {
        TEST_ASSERT_TRUE(system->x[i]==0);
        TEST_ASSERT_TRUE(system->y[i]==0);
        TEST_ASSERT_TRUE(system->vx[i]==0);
        TEST_ASSERT_TRUE(system->vy[i]==0);
        TEST_ASSERT_TRUE(system->mass[i]==0);
    }

    nbody_destroy(system);
}


void test_NBody_distance() {
    NBody* system = nbody_creat(2);
    TEST_ASSERT_NOT_NULL(system);

    system->x[0] = 2.0;
    system->x[1] = 4.0;
    system->y[0] = 1.0;
    system->y[1] = 1.0;
    
    double dist = compute_distance(system, 0, 1);
    TEST_ASSERT_EQUAL_DOUBLE(2.0, dist); 
    nbody_destroy(system);
}

void test_NBody_acceleration() {
    NBody* system = nbody_creat(2);
    TEST_ASSERT_NOT_NULL(system);

    system->x[0] = 0.0;
    system->y[0] = 0.0;
    system->mass[0] = 1.0;

    system->x[1] = 1.0;
    system->y[1] = 0.0;
    system->mass[1] = 1.0;

    compute_acceleration(system);

    double expected_ax_0 = G * system->mass[1] / (1.0 * 1.0 * 1.0);
    double expected_ay_0 = 0.0;

    double expected_ax_1 = -G * system->mass[0] / (1.0 * 1.0 * 1.0);
    double expected_ay_1 = 0.0;

    TEST_ASSERT_DOUBLE_WITHIN(1e-10, expected_ax_0, system->ax[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, expected_ay_0, system->ay[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, expected_ax_1, system->ax[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-10, expected_ay_1, system->ay[1]);

    nbody_destroy(system);
}

void test_NBody_kinetic_energy(){
    NBody* system=nbody_creat(2);
    system->mass[0]=1;
    system->vx[0]=0;
    system->vy[0]=1;

    system->mass[1]=1.5;
    system->vx[1]=1;
    system->vy[1]=2;

    double kin_ergy=compute_kinetic_energy(system);
    double T=0;
    for(int i=0; i<system->N_part; i++){
        T+=system->mass[i]*(system->vx[i]*system->vx[i]+system->vy[i]*system->vy[i])/2;
    }

    TEST_ASSERT_DOUBLE_WITHIN(1e-10, T, kin_ergy);

    nbody_destroy(system);
}

void test_2Body_potential_energy()
{
    double x[] = {0.0, 3.0};
    double y[] = {0.0, 4.0};
    double mass[] = {2.0, 3.0};

    NBody system = {
        .x = x,
        .y = y,
        .mass = mass,
        .N_part = 2
    };

    double expected = -G * 2.0 * 3.0 / 5.0;

    double result = compute_potential_energy(&system);

    TEST_ASSERT_DOUBLE_WITHIN(1e-20, expected, result);
}

void test_3Body_potential_energy()
{
    double x[] = {0.0, 3.0, 0.0};
    double y[] = {0.0, 0.0, 4.0};
    double mass[] = {1.0, 2.0, 3.0};

    NBody system = {
        .x = x,
        .y = y,
        .mass = mass,
        .N_part = 3
    };

    double expected = -G * (
        2.0 / 3.0 +
        3.0 / 4.0 +
        6.0 / 5.0
    );

    double result = compute_potential_energy(&system);

    TEST_ASSERT_DOUBLE_WITHIN(1e-20, expected, result);
}

void test_NBody_momentum_x()
{
    double mass[] = {2.0, 3.0, 4.0};
    double vx[] = {1.0, -2.0, 3.0};
    double vy[] = {0.0, 0.0, 0.0};

    NBody system = {
        .mass = mass,
        .vx = vx,
        .vy = vy,
        .N_part = 3
    };

    double expected = 8.0;
    double result = compute_momentum_x(&system);

    TEST_ASSERT_DOUBLE_WITHIN(1e-12, expected, result);
}

void test_NBody_momentum_y()
{
    double mass[] = {2.0, 3.0, 4.0};
    double vx[] = {0.0, 0.0, 0.0};
    double vy[] = {3.0, 2.0, -1.0};

    NBody system = {
        .mass = mass,
        .vx = vx,
        .vy = vy,
        .N_part = 3
    };

    double expected = 8.0;
    double result = compute_momentum_y(&system);

    TEST_ASSERT_DOUBLE_WITHIN(1e-12, expected, result);
}