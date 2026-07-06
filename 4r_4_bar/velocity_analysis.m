function [w3_of_coupler,w4_of_fl,v_of_confl,v_s_of_confl,v_of_conin,v_s_of_conin,accel_a_v,accel_a_s,alpha_of_coupler,alpha_of_follower,accl_fl_v,accl_fl_s]=velocity_analysis(crank,coupler,icr0,follower,frame,t2,t1,w2,cr_ang_acc)


%w3= angular vel. of coupler
% w4 = angular vel. of follower

r_cr =[(crank)*cosd(icr0)  (crank)*sind(icr0)  0];
r_co =[(coupler)*cos(t2)  -(coupler)*sin(t2)  0];
r_fl=[(follower)*cos(t1)  (follower)*sin(t1)  0];
k=[0 0 1];
% velocity of common point of crank and coupler  =vel_A
% velocity of common point of coupler and follower  = vel_B1 = vel_B2 
vel_A=w2*cross(k,r_cr);
magnitude_vel_A = norm(vel_A);
%fprintf('velocity of commom point of coupler and crank in vector form')
%disp(vel_A)
v_of_conin=vel_A;
%fprintf('velocity of commom point of coupler and crank in scalar form')
%disp(magnitude_vel_A)
v_s_of_conin=magnitude_vel_A;
syms w3 w4

vel_B1 = vel_A + w3*cross(k,r_co);
vel_B2 = w4*cross(k,r_fl);
solution_vel = vel_B1 - vel_B2 == 0;
answer_vel = solve(solution_vel,[w3 w4]);

w3 = double(answer_vel.w3);
%fprintf('w of coupler')
%disp(w3)
w3_of_coupler=w3;
w4 = double(answer_vel.w4);
%fprintf('w of follower')
%disp(w4)
w4_of_fl=w4;
vel_B = double(subs(vel_B2,w4));
mag_Vel_B = norm(vel_B);
%fprintf('velocity of commom point of coupler and follower in vector form')
%disp(vel_B)
v_of_confl=vel_B;
%fprintf('velocity of commom point of coupler and follower in scalar form')
%disp(mag_Vel_B)
v_s_of_confl=mag_Vel_B;

%% now we start accelration analysis:
syms co_ang_acc fl_ang_acc

acc_A =(cr_ang_acc*cross(k,r_cr))-((w2)^2)*r_cr;
%fprintf('accelration of commom point of coupler and crank in vector form is  ')
%disp(acc_A)
accel_a_v=acc_A;
acc_A_mag = double(norm(acc_A));
%fprintf('accelration of commom point of coupler and crank in scalar form is  ')
%disp(acc_A_mag)
accel_a_s=acc_A_mag;
acc_B1=acc_A + co_ang_acc*cross(k,r_co)-((w3)^2)*r_co;
acc_B2= fl_ang_acc*cross(k, r_fl)-((w4)^2)*r_fl;

solution_acc=acc_B2-acc_B1==0;
answer_acc = solve(solution_acc,[co_ang_acc fl_ang_acc]);


co_ang_acc = double(answer_acc.co_ang_acc);
%fprintf('alpha of coupler')
%disp(co_ang_acc)
alpha_of_coupler=co_ang_acc;

fl_ang_acc= double(answer_acc.fl_ang_acc);
%fprintf('alpha of follower')
%disp(fl_ang_acc)
alpha_of_follower=fl_ang_acc;
%fprintf('accelration of commom point of coupler and follower in vector form')
acc_B=double(subs(acc_B2,fl_ang_acc));
%disp(acc_B)
accl_fl_v=acc_B;
%fprintf('accelration of commom point of coupler and follower in scalar form')
mag_acc_B=double(norm(acc_B));
%disp(mag_acc_B)
accl_fl_s=mag_acc_B;
end