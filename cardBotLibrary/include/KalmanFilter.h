// Written by Sophie Yu, Aug 18. wrote this in one 3 hr sitting, may have bugs. 

#include "Eigen/Dense"
#include <iostream>
#pragma once

struct KalmanFilter{
    /*
    Constructor params:
    :param: Eigen Matrix of 
    */
    double dt;
    int n_, m_, c_, q_coeff, r_coeff;
    Eigen::MatrixXd state_, prev_state_, variance_, z_, F_, B_, Q_, H_, R_; 
    KalmanFilter(double timestep=0.01, int state_dim=9, int meas_dim=1, int control_dim = 2,
                double q_coefficient=0.01, double r_coefficient=0.1);

    void predict(Eigen::MatrixXd prev_state);
    void update(Eigen::MatrixXd measurements);

    // setters. if you can make this better, please do. 
    void set_F_(const Eigen::MatrixXd mat);
    void set_B_(const Eigen::MatrixXd mat);
    void set_Q_(const Eigen::MatrixXd mat);
    void set_H_(const Eigen::MatrixXd mat);
    void set_R_(const Eigen::MatrixXd mat);
    void set_variance_(const Eigen::MatrixXd mat);
};