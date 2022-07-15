# **Physics engine GPR4400** 
 **Aidan Cuennet grp921**

***

## table of contents

* **Introduction**
  - Engine overview
* **Colliders**
  - Circle Collider
* **Collisions**
  - Intersect
  - Resolve
* **Movement**
  - UARM
* **SFML**




***


***



## **introduction**

This 2D physics engine is made in c++ and for the third module (GPR4400) of the first year(grp921) of SAE institute.

this will be a wiki desbrining how the engine works as a whole.

### Engine overview

To further explain how the physics within this engine work, we will first describe its core elements.


***

**Body**

a body is an object that exists within the engine itself, this engine in particular contains a body for collisions and a rigibody.

**Rigidbody**

a rigidbody is a body that is affected by the engine's physics, the points on this body stays constant no matter the cirumstances.

**Collider**

Collider components define the shape of an object for the purposes of physical collisions. A collider, which is invisible, need not be the exact same shape as the object's transform.

**Transform**

a transform is used to store and manipulate the position, rotation and scale an object.

**Manifold**

A manifold is a topological space that is locally Euclidean (i.e., around every point, there is a neighborhood that is topologically the same as the open unit ball in. ). e.i. a circle, which what is used in this engine.

**Vectors**

Vectors define a direction in virtual space, but they can also be used to define points called vertices (plural of vertex), orientations, or even surface normals, which are the directions surfaces face.


***


## Colliders

All colliders in this particular Engine are of one specific type, and thus are all tied to the same struct `Circle` which manages all of the colliders and also its interactions with others of the same type.

### Circle Collider

The Circle Collider is the only collider within the engine, and is used accross the entirety of the code as a result. This Collider is Circle shaped and can always interact with others of its same type. It is defined by its center and its radius.


***


## Collisions

within this engine we have two steps to the actual collisions between two colliders : 

- **Intersect** which deals with the narrow phase of the collision, once the two colliders have intersected this function will deal with bouncing the colliders back and bringing back into a their previous broad phase states.
- **Resolve Intersect** which is all about the broad phase of the collision where the objects have not yet come into contact, but when the intersection is always checked to see if two colliders have come into contact.

here is an example of this phenomon in action in code : 
### **intersect**
`if (Intersect(c1, c2))
			{
				c1.center = RelocateCenter(c1, ContactPoint(c1, c2));
				c2.center = RelocateCenter(c2, ContactPoint(c1, c2));
				c1.velocity = c1.velocity * -c1.R;
				c2.velocity = c2.velocity * -c2.R;
			}`
> The code is trying to find the intersection of two circles.
 If there is an intersection, then it will move the center of one circle to be at the contact point between those two circles and change its velocity by a negative amount.
 it sets the center of c1 to be at the contact point between c1 and c2 and sets the center of c2 to be at the contact point between c1 and c2.
 it then scales down both objects by their respective radii, so that they move in opposite directions.


![intersect (2)](https://user-images.githubusercontent.com/71376109/179166791-0a73f61d-75af-4962-80a6-a8aed39eef07.png)


### **Resolve intersect**


`void ResolveIntersect(CircleMRUA& c1, CircleMRUA& c2)`
		`{`
			`std::cout << "Intersect!" << std::endl;`
			`//During impact`
			`float v1n = ComputeNormal(c1.center, ContactPoint(c1, c2)).x * c1.velocity.x + ComputeNormal(`
				`c1.center, ContactPoint(c1, c2)).y * c1.velocity.y;`
			`float v1g = ComputeTangent(c1.center, ContactPoint(c1, c2)).x * c1.velocity.x + ComputeTangent(`
				`c1.center, ContactPoint(c1, c2)).y * c1.velocity.y;`
			`float v2n = ComputeNormal(c2.center, ContactPoint(c1, c2)).x * c2.velocity.x + ComputeNormal(`
				`c2.center, ContactPoint(c1, c2)).y * c2.velocity.y;`
			`float v2g = ComputeTangent(c2.center, ContactPoint(c1, c2)).x * c2.velocity.x + ComputeTangent(`
				`c2.center, ContactPoint(c1, c2)).y * c2.velocity.y;`

			`//After impact`
			`c1.velocity.x = ComputeNormal(c1.center, ContactPoint(c1, c2)).x * v2n + ComputeTangent(`
				`c1.center, ContactPoint(c1, c2)).x * v1g * -c1.R;`
			`c1.velocity.y = ComputeNormal(c1.center, ContactPoint(c1, c2)).y * v2n + ComputeTangent(`
				`c1.center, ContactPoint(c1, c2)).y * v1g * -c1.R;`
			`c2.velocity.x = ComputeNormal(c2.center, ContactPoint(c1, c2)).x * v1n + ComputeTangent(`
				`c2.center, ContactPoint(c1, c2)).x * v2g * -c2.R;`
			`c2.velocity.y = ComputeNormal(c2.center, ContactPoint(c1, c2)).y * v1n + ComputeTangent(`
				`c2.center, ContactPoint(c1, c2)).y * v2g * -c2.R;`

in both the instances during the impact and after the impact here the resolve intersect function will keep calculating the contact points to make sure the objects are still in the midst of an intersection thus van trigger the intersect function above.


![resolve intersect (2)](https://user-images.githubusercontent.com/71376109/179166884-a1051894-5bdc-41df-b7b8-44fb9c847f32.png)



***

## Movement

movement here signifies the manner in which the Rigidbody moves with the forces applied to it, in the case of this engine, the type of movement used with these Rigibodies is UARM movement.

### UARM

Uniformly Accelerated Rectilinear Motion (UARM) is the motion of a moving object in a straight line with constant acceleration.

The use of the term rectilinear in the definition of UARM refers to motion in a straight line. When motion occurs in more than one axis, breaking down the motion into components based on the different axes simplifies its analysis.

here is an example of how it works in within the code : 

`struct CircleMRUA : public Circle {
		bool operator==(CircleMRUA c)
		{
			return(center == c.center && radius == c.radius);
		}
		Vector2f get_position_at_time(float time) const
		{
			return center + velocity * time;
		}
		Vector2f velocity = { 5.f, 5.f };
		const Vector2f G = { 0.f, 9.81f }; // G (9.81 m/s^2)
		const float R = 0.80f;
		float mass;
		void update_variable(double delta_time, int dx, int dy) {
			Vector2f previous_center = center;
			center =
				0.5 * G * delta_time * delta_time + // 1/2*G*t^2
				velocity * delta_time				// + v0*t
				+ center;							// + x0
			// delta x / delta t.
			velocity = (center - previous_center) * 1.0f / delta_time;
			printing_center_ = center * printing_m_;
			correct_position(dx, dy);
			correct_velocity(dx, dy);
			center = printing_center_ * 1 / printing_m_;
		}
		Vector2f get_printing_center() const { return printing_center_; }
		float get_radius_in_meters() const { return radius / printing_m_; }`


the movement here fits UARM, however, forces such as gravity and mass were added which will affect the rigibody as it travels, thus not keeping its usually constant velocity. It will eventually stop once enough time has passed.



***

## SFML

Simple and Fast Multimedia Library (SFML) is a cross-platform software development library designed to provide a simple application programming interface (API) to various multimedia components in computers

this engine uses SFML to allow it to have a graphical dimension en be able to be seen by the human eye. here are the various SFML tools used in this engine.

`void UpdateDrawData(double delta_time) {
			PhysicMRUA::UpdateDrawData(delta_time);
			circle_shapes_.clear();
			for (const auto& circle : circles_) {
				srand(time(NULL));
				sf::CircleShape circle_shape;
				circle_shape.setRadius(circle.radius);
				circle_shape.setOutlineColor(circle.color);
				circle_shape.setOutlineThickness(2);
				circle_shape.setPosition({ circle.get_printing_center().x - circle.radius,
					circle.get_printing_center().y - circle.radius });
				circle_shapes_.push_back(circle_shape);
			}
		}`

This function is called every frame, and it updates all of the shapes in a circle with new data.
 The circles are cleared out before each loop iteration so that they don't overlap or have old data from previous loops.
 The code then iterates through all of the circles in a for loop, creating a new shape for each one and setting its radius to be equal to the radius of that particular circle's shape.
 It also sets its outline color and thickness based on what was set previously for that particular circle's shape, as well as setting its position relative to where it would be if it were drawn at center x-y coordinates (the printing center).

`void Render(sf::RenderWindow& window) const {
			for (auto& circle : circle_shapes_)
				window.draw(circle);
		}`

The code creates a RenderWindow object and renders the shapes of circles in it.

`int main(int ac, char** av) {
	auto videoMode = sf::VideoMode(1280, 720);
	sf::RenderWindow window(videoMode, "Physic simulator sphere Viewer");
	sf::Mouse mouse;
	window.setFramerateLimit(60);`

The code starts by declaring a variable named videoMode.
 This is an sf::VideoMode object that represents the window's resolution and frame rate.
 The code then creates a new RenderWindow object called window with this video mode, and sets its name to "Physic simulator sphere Viewer".
 The next line of code declares a variable named mouse.
 It is declared as an sf::Mouse object that will be used for input from the user in order to control the physics simulation.
 The final line of code calls setFramerateLimit() on window, which limits the framerate at 60 frames per second (fps).
 The code will create a window that is 1280x720 pixels, before it also creates a mouse object with the name "mouse" and will also set the framerate limit to 60 frames per second.

this function allows for a window to be displayed when the engine is launched.

the main reason for SFML in this engine is not only to allow objects to have a visible form, but also to facilitate user input, here is an example within the code itself : 

`while (window.pollEvent(event)) {
			
			if (event.type == sf::Event::Closed)
				window.close();
			if (event.type == sf::Event::KeyPressed)`

The code starts by creating a new window.
 The code then creates an event listener for the window's closed event, which is fired when the user closes the window.
 The next line of code checks to see if there are any events that have been received from the browser and handles them accordingly.
 If there are no more events, it will close the window with a call to its close() method.
 If there is an event that has been received, it will check to see if it was a key press or not and handle accordingly: if (event.type == sf::Event::KeyPressed) { // Handle key presses here }

`if (event.key.code == sf::Keyboard::Key::Q)`
				`{`
					`physic_sym.CreateCircle({ static_cast<float>(mouse.getPosition(window).x / 100), static_cast<float>(mouse.getPosition(window).y / 100) }, 10.f, { 4.f, 4.f }, 20.f);`
				`}`
				`if (event.key.code == sf::Keyboard::Key::W)`
				`{`
					`physic_sym.CreateCircle({ static_cast<float>(mouse.getPosition(window).x / 100), static_cast<float>(mouse.getPosition(window).y / 100) }, 20.f, { 4.f, 4.f }, 30.f);`
				`}`
				`if (event.key.code == sf::Keyboard::Key::E)`
				`{`
					`physic_sym.CreateCircle({ static_cast<float>(mouse.getPosition(window).x / 100), static_cast<float>(mouse.getPosition(window).y / 100) }, 30.f, { 4.f, 4.f }, 30.f);`
				`}`
				`if (event.key.code == sf::Keyboard::Key::R)`
				`{`
					`physic_sym.CreateCircle({ static_cast<float>(mouse.getPosition(window).x / 100), static_cast<float>(mouse.getPosition(window).y / 100) }, 40.f, { 4.f, 4.f }, 40.f);`
				`}`
				`if (event.key.code == sf::Keyboard::Key::T)`
					`physic_sym.Init();`
				`if (event.key.code == sf::Keyboard::Key::Escape)`
					`window.close();}`

this piece of code here allows the user of the engine to create circles of different sizes with different keys on their keyboard, as well as being able to create them on the mouse's own position, therefore allowing more freedom of movement than a fixed spawn location.

`auto end = std::chrono::steady_clock::now();
		using second = std::chrono::duration<double>;
		delta_time = std::chrono::duration_cast<second>(end - previous).count();
		previous = end;
		physic_sym.UpdateDrawData(delta_time);
		window.clear(sf::Color::Black);
		physic_sym.Render(window);
		window.display();`

this is the last SFML piece of code, and allows for the engine's world to end.
he code starts by declaring a variable called end.
 This is the time when the game will be over, so it needs to be a steady clock.
 Next, we declare another variable called delta_time which is going to store how long it takes for one second in our game world.
The last line of code sets the value of previous back to end because that's what was passed in as an argument when this function was created.
Finally, window displays itself after calling physic_sym's Render function with no arguments specified because there is nothing else left on screen at this point other than black pixels and they don't need any special treatment before.

this is every central part of SFML used in this engine.