function[l6dot,theta4dot,s4dot,s4doubledot,l6doubledot,theta4doubledot,theta5doubledot]=velocity_quickreturn(l4,theta4,l5,theta5,theta,thetadot,l1,l2,s4,thetadoubledot)

theta4dot=thetadot*cosd(theta4)*cosd(theta4)*((secd(theta))^2+(l1/l2)*secd(theta)*tand(theta));

theta5dot=(l4/l5)*(cosd(theta4)/cosd(theta5))*theta4dot;
s4dot=(l1*l2/s4)*cosd(theta)*thetadot;
l6dot=-l4*sind(theta4)*theta4dot+l5*sind(theta5)*theta5dot;
theta4doubledot=thetadoubledot*cosd(theta4)*cosd(theta4)*((secd(theta))^2+(l1/l2)*secd(theta)*tand(theta))-thetadot*theta4dot*sind(2*theta4)*cosd(theta4)*cosd(theta4)*((secd(theta))^2+(l1/l2)*secd(theta)*tand(theta))+((thetadot*cosd(theta4))^2)*(2*secd(theta)*secd(theta)*tand(theta)+(l1/l2)*(2*(secd(theta))^3-secd(theta)));
theta5doubledot=secd(theta5)*(theta5dot*theta5dot*sind(theta5)+(l4/l5)*theta4doubledot*cosd(theta4)-(l4/l5)*sind(theta4)*theta4dot*theta4dot);
l6doubledot=l5*cosd(theta5)*theta5dot*theta5dot+l5*sind(theta5)*theta5doubledot-l4*cosd(theta4)*theta4dot*theta4dot-l4*sind(theta4)*theta4doubledot;

s4doubledot=(l1*l2*cosd(theta)*thetadoubledot-(l1*l2)*sind(theta)*(thetadot*thetadot)-s4dot*s4dot)/s4;



end