// Written by Sophie Yu, Aug 18. wrote this in one 3 hr sitting, may have bugs. 

#include "Eigen/Dense"
#include <iostream>
#include "KalmanFilter.h"


KalmanFilter::KalmanFilter(double timestep, int state_dim, int meas_dim, int control_dim,
                            double q_coefficient, double r_coefficient) : 
                    dt(timestep), n_(state_dim), m_(meas_dim), c_(control_dim), 
                    q_coeff(q_coefficient), r_coeff(r_coefficient)
{
    // important state matrixes, meaning they change over time. Variance is not set

    state_ = Eigen::MatrixXd::Zero(n_, 1); // default 9x1 representing {x,vx,ax,y,vy,ay,theta,omega,alpha}
    variance_ = Eigen::MatrixXd::Zero(n_,n_); 

    // important constant matrixes. you have to set F,B,H and tune q_coeff and r_coeff
    
    F_ = Eigen::MatrixXd::Identity(n_, n_); // state transition matrix ... NOT usable as is
    B_ = Eigen::MatrixXd::Zero(n_ , c_); // control inputs to state var matrix transformation... NOT usable as is
    Q_ = Eigen::MatrixXd::Identity(n_,n_) * q_coeff; // variance increase over predictions... needs tuning on "0.01"
    H_ = Eigen::MatrixXd::Zero(m_,n_); // state var to encoded outputs ... NOT usable as is
    R_ = Eigen::MatrixXd::Identity(m_, m_) * r_coeff; // measurement variance ... needs tuning on "0.1"
}

void KalmanFilter::predict(Eigen::MatrixXd control_inputs){
    prev_state_ = state_;
    state_ = F_ * prev_state_ + B_ * control_inputs;
    variance_ = F_ * variance_ * F_.transpose() + Q_;
}

void KalmanFilter::update(Eigen::MatrixXd measurements){ 
    // sophie todo tmrw, make this a 'switch/case' to several other update funcs.
    //rn update is if measurement is just distance sensor facing in x-direction
    double distance = measurements(0,0);
    double X_wall = 0;
    
    Eigen::MatrixXd modified_meas = Eigen::MatrixXd::Constant(1,1,X_wall - distance);
    Eigen::MatrixXd y = modified_meas - H_ * state_;

    Eigen::MatrixXd K = variance_ * H_.transpose() * (H_ * variance_ * H_.transpose() + R_).inverse();

    state_ = prev_state_ + K * y;
    variance_ = (Eigen::MatrixXd::Identity(n_, n_) - K * H_) * variance_;
}

// setters. if you can make this better, please do. 
void KalmanFilter::set_F_(const Eigen::MatrixXd mat){ 
    if(mat.rows()==n_ && mat.cols()==n_){F_ = mat;}
    else {std::invalid_argument("F is nxn");}}

void KalmanFilter::set_B_(const Eigen::MatrixXd mat){ 
    if(mat.rows()==n_ && mat.cols()==c_){B_ = mat;}
    else {std::invalid_argument("B is nxc");}}

void KalmanFilter::set_Q_(const Eigen::MatrixXd mat){ 
    if(mat.rows()==n_ && mat.cols()==n_){Q_ = mat;}
    else {std::invalid_argument("Q is nxn");}}

void KalmanFilter::set_H_(const Eigen::MatrixXd mat){ 
    if(mat.rows()==m_ && mat.cols()==n_){H_ = mat;}
    else {std::invalid_argument("H is mxn");}}

void KalmanFilter::set_R_(const Eigen::MatrixXd mat){ 
    if(mat.rows()==m_ && mat.cols()==m_){R_ = mat;}
    else {std::invalid_argument("R is mxm");}}

void KalmanFilter::set_variance_(const Eigen::MatrixXd mat){ 
    if(mat.rows()==n_ && mat.cols()==n_){variance_ = mat;}
    else {std::invalid_argument("variance is nxn");}}