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
  - MRUA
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

- **Intersect** which is all about the broad phase of the collision where the objects have not yet come into contact, but when the intersection is always checked to see if two colliders have come into contact.
- **Resolve Intersect** which deals with the narrow phase of the collision, once the two colliders have intersected this function will deal with bouncing the colliders back and bringing back into a their previous broad phase states.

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

### **Resolve intersect**

`void ResolveIntersect(CircleMRUA& c1, CircleMRUA& c2)
		{
			std::cout << "Intersect!" << std::endl;
			//During impact
			float v1n = ComputeNormal(c1.center, ContactPoint(c1, c2)).x * c1.velocity.x + ComputeNormal(
				c1.center, ContactPoint(c1, c2)).y * c1.velocity.y;
			float v1g = ComputeTangent(c1.center, ContactPoint(c1, c2)).x * c1.velocity.x + ComputeTangent(
				c1.center, ContactPoint(c1, c2)).y * c1.velocity.y;
			float v2n = ComputeNormal(c2.center, ContactPoint(c1, c2)).x * c2.velocity.x + ComputeNormal(
				c2.center, ContactPoint(c1, c2)).y * c2.velocity.y;
			float v2g = ComputeTangent(c2.center, ContactPoint(c1, c2)).x * c2.velocity.x + ComputeTangent(
				c2.center, ContactPoint(c1, c2)).y * c2.velocity.y;

			//After impact
			c1.velocity.x = ComputeNormal(c1.center, ContactPoint(c1, c2)).x * v2n + ComputeTangent(
				c1.center, ContactPoint(c1, c2)).x * v1g * -c1.R;
			c1.velocity.y = ComputeNormal(c1.center, ContactPoint(c1, c2)).y * v2n + ComputeTangent(
				c1.center, ContactPoint(c1, c2)).y * v1g * -c1.R;
			c2.velocity.x = ComputeNormal(c2.center, ContactPoint(c1, c2)).x * v1n + ComputeTangent(
				c2.center, ContactPoint(c1, c2)).x * v2g * -c2.R;
			c2.velocity.y = ComputeNormal(c2.center, ContactPoint(c1, c2)).y * v1n + ComputeTangent(
				c2.center, ContactPoint(c1, c2)).y * v2g * -c2.R;
`



