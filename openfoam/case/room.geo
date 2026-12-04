// Geometry in metres. Educational 20 x 10 m room, two 2 m exits.
// Built-in CAD kernel; explicit outer edges preserve both door segments.
lc = 0.25;
lcObstacle = 0.15;
Point(1) = {0,0,0,lc};
Point(2) = {20,0,0,lc};
Point(3) = {20,1,0,lc};
Point(4) = {20,3,0,lc};
Point(5) = {20,7,0,lc};
Point(6) = {20,9,0,lc};
Point(7) = {20,10,0,lc};
Point(8) = {0,10,0,lc};
Line(1) = {1,2};
Line(2) = {2,3};
Line(3) = {3,4}; // lower exit
Line(4) = {4,5};
Line(5) = {5,6}; // upper exit
Line(6) = {6,7};
Line(7) = {7,8};
Line(8) = {8,1};
Curve Loop(1) = {1,2,3,4,5,6,7,8};

// Circular hole: centre (10,5), radius 1 m.
Point(9) = {10,5,0,lcObstacle};
Point(10) = {11,5,0,lcObstacle};
Point(11) = {10,6,0,lcObstacle};
Point(12) = {9,5,0,lcObstacle};
Point(13) = {10,4,0,lcObstacle};
Circle(9) = {10,9,11};
Circle(10) = {11,9,12};
Circle(11) = {12,9,13};
Circle(12) = {13,9,10};
Curve Loop(2) = {9,10,11,12};
Plane Surface(1) = {1,2};

// Computational extrusion, not a physical ceiling height.
out[] = Extrude {0,0,1} { Surface{1}; Layers{1}; Recombine; };
exit1[] = Surface In BoundingBox {19.9999,0.9999,-0.0001,20.0001,3.0001,1.0001};
exit2[] = Surface In BoundingBox {19.9999,6.9999,-0.0001,20.0001,9.0001,1.0001};
obstacle[] = Surface In BoundingBox {8.9999,3.9999,-0.0001,11.0001,6.0001,1.0001};
walls[] = Abs(Boundary{ Volume{out[1]}; });
walls[] -= {1,out[0]};
walls[] -= exit1[];
walls[] -= exit2[];
walls[] -= obstacle[];

Physical Volume("floor") = {out[1]};
Physical Surface("frontAndBack") = {1,out[0]};
Physical Surface("exit1") = {exit1[]};
Physical Surface("exit2") = {exit2[]};
Physical Surface("obstacle") = {obstacle[]};
Physical Surface("walls") = {walls[]};
Mesh.MshFileVersion = 2.2;
Mesh.ElementOrder = 1;
