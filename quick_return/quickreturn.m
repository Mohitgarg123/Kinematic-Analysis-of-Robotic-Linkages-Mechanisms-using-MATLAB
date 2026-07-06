%HERE l1,l2,,l4,l5,l6 are the lengths of that bar given in the slide
%KINEMATIC ANALYSIS OF MECHANISM
l1=input("l1: ");
l2=input("l2: ");
l4=input("l4: ");
l5=input("l5: ");
l6=input("l6: ");
crank_angle=input("initial crank angle:");
thetadot=input("initial crank angular velocity: ");
thetadoubledot=input("initial crank angular accelaration:");
theta=crank_angle:1:360+crank_angle;
for i =1:length(theta)
s4(i)=sqrt(l1^2+l2^2+2*l1*l2*sind(theta(i)));
if imag(s4(i))~=0
    fprintf("NOT POSSIBLE");
    break;
end
theta4(i)=acosd(l2*cosd(theta(i))/s4(i));
%if theta4(i)<0 
 %   theta4(i)=theta4(i)+180;
%end
o2x(i)=0;
o2y(i)=0;
o4x(i)=0;
o4y(i)=-l1;
ax(i)=l2*cosd(theta(i));
ay(i)=l2*sind(theta(i));
bx(i)=l4*cosd(theta4(i));
by(i)=l4*sind(theta4(i))-l1;
theta5(i)=180+asind((l4*sind(theta4(i))-l6-l1)/l5);
s6(i)=l4*cosd(theta4(i))-l5*cosd(theta5(i));
[l6dot(i),theta4dot(i),s4dot(i),s4doubledot(i),l6doubledot(i),theta4doubledot(i),theta5doubledot(i)]=velocity_quickreturn(l4,theta4(i),l5,theta5(i),theta(i),thetadot,l1,l2,s4(i),thetadoubledot);
%theta4dot(i)
cx(i)=s6(i);
cy(i)=l6;
clf;
subplot(1,2,1);
link5=line([bx(i) cx(i)],[by(i) cy(i)]);
crank=line([o2x(i) ax(i)],[o2y(i) ay(i)],'color','g');
crank2=line([o4x(i) bx(i)],[o4y(i) by(i)],'color','m');
grid on;
axis equal;
axis([-90 90 -90 90]);
hold on;
subplot(1,2,2);
text(-20,20,"slider velocity:"+l6dot(i));
text(-20,15,"rocker angular velocity:"+theta4dot(i));
text(-20,5,"accelaration of slider:"+l6doubledot(i));
text(-20,0,"ang. accl of rocker:"+theta4doubledot(i));
text(-20,-5,"slider velocity along slot:"+s4dot(i));
slider_accl_along_slot(i)=-s4doubledot(i)+theta4dot(i)*theta4dot(i)*s4(i);
coriolis(i)=2*theta4dot(i)*s4dot(i);
tangential(i)=s4(i)*theta4doubledot(i);
toltal_prep_accl(i)=coriolis(i)+tangential(i);
text(-20,-10,"slider accelaration along slot"+slider_accl_along_slot(i));
text(-20,-15,"slider accl.prep.to.slot"+toltal_prep_accl(i));

axis equal;
axis([-20 20 -20 20]);
drawnow;
end