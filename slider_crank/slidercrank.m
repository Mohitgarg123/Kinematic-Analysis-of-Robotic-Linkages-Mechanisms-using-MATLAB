in=input("length of input link: ");
co=input("coupler len:");
e=input("e=");
initial_crank_angle=input("initial crank angle:");
initial_velocity_of_input=input("initial angular velocity of input:");
alpha=input("angular accelaration of input :");
  theta=initial_crank_angle:1:360+initial_crank_angle;

 for i= 1:length(theta)
  ox(i)=0;
  oy(i)=0;
  ax(i)=in*cosd(theta(i));
  ay(i)=in*sind(theta(i));
  %k(i)=(in*sind(theta(i))-e)/co;
  %mg(i)=sqrt(co*co-(in*sind(theta(i))-e)^2);
    theta3(i)=asind((e-in*sind(theta(i)))/co);
        if imag(theta3(i))~=0
            fprintf("NOT POSSIBLE");
            break;
  bx(i)=in*cosd(theta(i))+co*cosd(theta3(i));
  by(i)=e;
  clf;
subplot(1,2,1);
inputlink=line([ox(i) ax(i)],[oy(i) ay(i)],'color','m','linewidth',1);
couplerlink=line([ax(i) bx(i)],[ay(i) by(i)],'color','b','linewidth',1);

%fixedlink=line([500 -500],[e e],'color','r','linewidth',3);
B_circ = viscircles([bx(i) by(i)],0.1);
[w_of_coupler,velocity_of_follower]=velocity_analysis_of_slider_crank(theta(i),theta3(i),in,co,initial_velocity_of_input);
[angular_accelaration_of_coupler,accelaration_of_slider]=accelaration_analysis_of_slider_crank(in,alpha,theta(i),initial_velocity_of_input,w_of_coupler,co,theta3(i));
grid on;
axis equal;
axis([-(in+co) (in+co) -(in+co) (in+co)]);
hold on;
subplot(1,2,2);
text(-9,5,"angular vel. of coupler: "+w_of_coupler);
text(-9,2,"velocity of slider: "+velocity_of_follower);
text(-9,-3,"accelaration of slider"+accelaration_of_slider);
text(-9,-5,"ang. accelaration of coupler"+angular_accelaration_of_coupler);
grid on;
axis equal;
axis([-9 9 -9 9]);
drawnow;



 end

