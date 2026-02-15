#define IMPLEMENT_API
#include <hx/CFFI.h>
#include "box2d/box2d.h"

#include <map>

static std::map<int, b2World*> worlds;
static std::map<int, b2Body*> bodies;
static std::map<int, b2Joint*> joints;
static std::map<int, b2Body*> worldGrounds;
static int nextWorldId = 1;
static int nextBodyId = 1;
static int nextJointId = 1;

value box2d_create_world(value gravityX, value gravityY) {
    float gx = val_float(gravityX);
    float gy = val_float(gravityY);
    
    b2Vec2 gravity(gx, gy);
    b2World* world = new b2World(gravity);
    
    int id = nextWorldId++;
    worlds[id] = world;
    b2BodyDef groundDef;
    groundDef.position.Set(0.0f, 0.0f);
    b2Body* ground = world->CreateBody(&groundDef);
    worldGrounds[id] = ground;
    
    return alloc_int(id);
}
DEFINE_PRIM(box2d_create_world, 2);

value box2d_create_revolute_joint_world(value worldId, value bodyId, value anchorX, value anchorY) {
    int wId = val_int(worldId);
    if (worlds.find(wId) == worlds.end()) return alloc_null();
    b2World* world = worlds[wId];

    int bId = val_int(bodyId);
    if (bodies.find(bId) == bodies.end()) return alloc_null();
    b2Body* bodyA = bodies[bId];

    b2Body* bodyB = worldGrounds[wId];
    if (bodyB == nullptr) return alloc_null();

    b2Vec2 anchor(val_float(anchorX), val_float(anchorY));
    b2RevoluteJointDef jd;
    jd.Initialize(bodyA, bodyB, anchor);
    b2Joint* joint = world->CreateJoint(&jd);
    int id = nextJointId++;
    joints[id] = joint;
    return alloc_int(id);
}
DEFINE_PRIM(box2d_create_revolute_joint_world, 4);

value box2d_set_body_transform(value bodyId, value x, value y) {
    int bId = val_int(bodyId);
    if (bodies.find(bId) == bodies.end()) return alloc_null();
    
    b2Body* body = bodies[bId];
    float angle = body->GetAngle();
    body->SetTransform(b2Vec2(val_float(x), val_float(y)), angle);
    
    return alloc_null();
}
DEFINE_PRIM(box2d_set_body_transform, 3);

value box2d_create_revolute_joint_between(value worldId, value bodyAId, value bodyBId, value anchorX, value anchorY) {
    int wId = val_int(worldId);
    if (worlds.find(wId) == worlds.end()) return alloc_null();
    b2World* world = worlds[wId];

    int aId = val_int(bodyAId);
    int bId = val_int(bodyBId);
    if (bodies.find(aId) == bodies.end() || bodies.find(bId) == bodies.end()) return alloc_null();
    b2Body* bodyA = bodies[aId];
    b2Body* bodyB = bodies[bId];

    b2Vec2 anchor(val_float(anchorX), val_float(anchorY));
    b2RevoluteJointDef jd;
    jd.Initialize(bodyA, bodyB, anchor);
    b2Joint* joint = world->CreateJoint(&jd);
    int id = nextJointId++;
    joints[id] = joint;
    return alloc_int(id);
}
DEFINE_PRIM(box2d_create_revolute_joint_between, 5);

value box2d_destroy_joint(value worldId, value jointId) {
    int wId = val_int(worldId);
    if (worlds.find(wId) == worlds.end()) return alloc_null();
    b2World* world = worlds[wId];

    int jId = val_int(jointId);
    if (joints.find(jId) == joints.end()) return alloc_null();

    b2Joint* joint = joints[jId];
    world->DestroyJoint(joint);
    joints.erase(jId);
    return alloc_null();
}
DEFINE_PRIM(box2d_destroy_joint, 2);

value box2d_create_body(value worldId, value type, value x, value y) {
    int wId = val_int(worldId);
    
    if (worlds.find(wId) == worlds.end()) {
        return alloc_null();
    }
    
    b2World* world = worlds[wId];
    
    b2BodyDef bodyDef;
    bodyDef.type = (b2BodyType)val_int(type);
    bodyDef.position.Set(val_float(x), val_float(y));
    
    b2Body* body = world->CreateBody(&bodyDef);
    
    int id = nextBodyId++;
    bodies[id] = body;
    
    return alloc_int(id);
}
DEFINE_PRIM(box2d_create_body, 4);

value box2d_add_box_fixture(value bodyId, value halfWidth, value halfHeight, value density) {
    int bId = val_int(bodyId);
    
    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }
    
    b2Body* body = bodies[bId];
    
    b2PolygonShape boxShape;
    boxShape.SetAsBox(val_float(halfWidth), val_float(halfHeight));
    
    b2FixtureDef fixtureDef;
    fixtureDef.shape = &boxShape;
    fixtureDef.density = val_float(density);
    fixtureDef.friction = 0.3f;
    
    body->CreateFixture(&fixtureDef);
    
    return alloc_null();
}
DEFINE_PRIM(box2d_add_box_fixture, 4);

value box2d_world_step(value worldId, value timeStep, value velocityIterations, value positionIterations) {
    int wId = val_int(worldId);
    
    if (worlds.find(wId) == worlds.end()) {
        return alloc_null();
    }
    
    b2World* world = worlds[wId];
    world->Step(val_float(timeStep), val_int(velocityIterations), val_int(positionIterations));
    
    return alloc_null();
}

value box2d_add_circle_fixture(value bodyId, value radius, value density) {
    int bId = val_int(bodyId);
    
    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }
    
    b2Body* body = bodies[bId];
    
    b2CircleShape circleShape;
    circleShape.m_radius = val_float(radius);
    
    b2FixtureDef fixtureDef;
    fixtureDef.shape = &circleShape;
    fixtureDef.density = val_float(density);
    fixtureDef.friction = 0.3f;
    
    body->CreateFixture(&fixtureDef);
    
    return alloc_null();
}
DEFINE_PRIM(box2d_add_circle_fixture, 3);


DEFINE_PRIM(box2d_world_step, 4);

value box2d_get_body_position(value bodyId) {
    int bId = val_int(bodyId);
    
    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }
    
    b2Body* body = bodies[bId];
    b2Vec2 pos = body->GetPosition();
    
    value result = alloc_array(2);
    val_array_set_i(result, 0, alloc_float(pos.x));
    val_array_set_i(result, 1, alloc_float(pos.y));
    
    return result;
}
DEFINE_PRIM(box2d_get_body_position, 1);

value box2d_get_body_angle(value bodyId) {
    int bId = val_int(bodyId);

    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }

    b2Body* body = bodies[bId];
    float a = body->GetAngle();

    return alloc_float(a);
}
DEFINE_PRIM(box2d_get_body_angle, 1);

value box2d_set_angular_velocity(value bodyId, value omega) {
    int bId = val_int(bodyId);

    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }

    b2Body* body = bodies[bId];
    body->SetAngularVelocity(val_float(omega));

    return alloc_null();
}
DEFINE_PRIM(box2d_set_angular_velocity, 2);

value box2d_get_angular_velocity(value bodyId) {
    int bId = val_int(bodyId);

    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }

    b2Body* body = bodies[bId];
    float w = body->GetAngularVelocity();

    return alloc_float(w);
}
DEFINE_PRIM(box2d_get_angular_velocity, 1);

value box2d_apply_torque(value bodyId, value torque) {
    int bId = val_int(bodyId);

    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }

    b2Body* body = bodies[bId];
    body->ApplyTorque(val_float(torque), true);

    return alloc_null();
}
DEFINE_PRIM(box2d_apply_torque, 2);

value box2d_apply_force(value bodyId, value forceX, value forceY) {
    int bId = val_int(bodyId);

    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }

    b2Body* body = bodies[bId];
    b2Vec2 f(val_float(forceX), val_float(forceY));
    body->ApplyForceToCenter(f, true);

    return alloc_null();
}
DEFINE_PRIM(box2d_apply_force, 3);

value box2d_apply_linear_impulse(value bodyId, value impulseX, value impulseY) {
    int bId = val_int(bodyId);

    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }

    b2Body* body = bodies[bId];
    b2Vec2 imp(val_float(impulseX), val_float(impulseY));
    body->ApplyLinearImpulseToCenter(imp, true);

    return alloc_null();
}
DEFINE_PRIM(box2d_apply_linear_impulse, 3);

value box2d_set_linear_velocity(value bodyId, value vx, value vy) {
    int bId = val_int(bodyId);

    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }

    b2Body* body = bodies[bId];
    body->SetLinearVelocity(b2Vec2(val_float(vx), val_float(vy)));

    return alloc_null();
}
DEFINE_PRIM(box2d_set_linear_velocity, 3);

value box2d_get_linear_velocity(value bodyId) {
    int bId = val_int(bodyId);

    if (bodies.find(bId) == bodies.end()) {
        return alloc_null();
    }

    b2Body* body = bodies[bId];
    b2Vec2 vel = body->GetLinearVelocity();

    value result = alloc_array(2);
    val_array_set_i(result, 0, alloc_float(vel.x));
    val_array_set_i(result, 1, alloc_float(vel.y));

    return result;
}
DEFINE_PRIM(box2d_get_linear_velocity, 1);

value box2d_set_fixture_restitution(value bodyId, value fixtureIndex, value restitution) {
    int bId = val_int(bodyId);
    if (bodies.find(bId) == bodies.end()) return alloc_null();
    
    b2Body* body = bodies[bId];
    int index = val_int(fixtureIndex);
    int currentIndex = 0;
    
    for (b2Fixture* f = body->GetFixtureList(); f; f = f->GetNext()) {
        if (currentIndex == index) {
            f->SetRestitution(val_float(restitution));
            return alloc_bool(true);
        }
        currentIndex++;
    }
    return alloc_null();
}
DEFINE_PRIM(box2d_set_fixture_restitution, 3);

value box2d_set_fixture_friction(value bodyId, value fixtureIndex, value friction) {
    int bId = val_int(bodyId);
    if (bodies.find(bId) == bodies.end()) return alloc_null();
    
    b2Body* body = bodies[bId];
    int index = val_int(fixtureIndex);
    int currentIndex = 0;
    
    for (b2Fixture* f = body->GetFixtureList(); f; f = f->GetNext()) {
        if (currentIndex == index) {
            f->SetFriction(val_float(friction));
            return alloc_bool(true);
        }
        currentIndex++;
    }
    return alloc_null();
}
DEFINE_PRIM(box2d_set_fixture_friction, 3);

value box2d_set_fixture_density(value bodyId, value fixtureIndex, value density) {
    int bId = val_int(bodyId);
    if (bodies.find(bId) == bodies.end()) return alloc_null();
    
    b2Body* body = bodies[bId];
    int index = val_int(fixtureIndex);
    int currentIndex = 0;
    
    for (b2Fixture* f = body->GetFixtureList(); f; f = f->GetNext()) {
        if (currentIndex == index) {
            f->SetDensity(val_float(density));
            body->ResetMassData();
            return alloc_bool(true);
        }
        currentIndex++;
    }
    return alloc_null();
}
DEFINE_PRIM(box2d_set_fixture_density, 3);

value box2d_set_body_linear_damping(value bodyId, value damping) {
    int bId = val_int(bodyId);
    if (bodies.find(bId) == bodies.end()) return alloc_null();
    
    b2Body* body = bodies[bId];
    body->SetLinearDamping(val_float(damping));
    return alloc_null();
}
DEFINE_PRIM(box2d_set_body_linear_damping, 2);

value box2d_set_body_angular_damping(value bodyId, value damping) {
    int bId = val_int(bodyId);
    if (bodies.find(bId) == bodies.end()) return alloc_null();
    
    b2Body* body = bodies[bId];
    body->SetAngularDamping(val_float(damping));
    return alloc_null();
}
DEFINE_PRIM(box2d_set_body_angular_damping, 2);

value box2d_set_body_gravity_scale(value bodyId, value scale) {
    int bId = val_int(bodyId);
    if (bodies.find(bId) == bodies.end()) return alloc_null();
    
    b2Body* body = bodies[bId];
    body->SetGravityScale(val_float(scale));
    return alloc_null();
}
DEFINE_PRIM(box2d_set_body_gravity_scale, 2);

extern "C" void box2d_main() {
    // what do i put here man
}
DEFINE_ENTRY_POINT(box2d_main);