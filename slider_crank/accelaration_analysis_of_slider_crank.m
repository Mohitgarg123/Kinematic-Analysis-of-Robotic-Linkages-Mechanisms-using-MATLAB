function [angular_accelaration_of_coupler,accelaration_of_slider]=accelaration_analysis_of_slider_crank(in,alpha,theta,w2,w3,co,theta3)
angular_accelaration_of_coupler=((-in*alpha*cosd(theta))+in*w2*w2*sind(theta)+co*w3*w3*sind(theta3))/(co*cosd(theta3));

accelaration_of_slider=(in*alpha*sind(theta3-theta)-(in*w2*w2*cosd(theta3-theta))-(co*w3*w3))/cosd(theta3);
end