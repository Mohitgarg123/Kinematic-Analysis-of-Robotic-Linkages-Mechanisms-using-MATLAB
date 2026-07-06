function [w_of_coupler,velocity_of_follower]=velocity_analysis_of_slider_crank(theta2,theta3,l2,l3,w2)
w_of_coupler=(-1*l2*w2*cosd(theta2))/(l3*cosd(theta3));
velocity_of_follower=(l2*w2*sind(theta3-theta2))/cosd(theta3);

end