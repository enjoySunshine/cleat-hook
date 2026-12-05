import { describe, it, expect, vi } from "vitest";

import { World } from "../dynamics/World";
import { Vec2 } from "../common/Vec2";
import { BoxShape } from "../collision/shape/BoxShape";
import { RopeJoint } from "../dynamics/joint/RopeJoint";
import { DistanceJoint } from "../dynamics/joint/DistanceJoint";
import { Serializer } from "../serializer/index";

const DT = 1 / 60;
const STEPS = 180;

// Exact trajectory produced by the engine after the rope is released at the
// end of the first (overloaded) step: 179 free semi-implicit Euler steps.
const FALL_Y = -48.75000000000003;
const FALL_VY = -29.833333333333407;

type Placement = "rope" | "hook";
type JointKind = "rope" | "distance";

interface BuiltScene {
  world: World;
  hook: ReturnType<World["createBody"]>;
  box: ReturnType<World["createBody"]>;
  joint: RopeJoint | DistanceJoint;
}

/**
 * Build the canonical cleat-hook scene from the task statement:
 *  - static hook at (0, 0) with no fixtures,
 *  - dynamic 1x1 box (half extents 0.5) density 2 -> mass 2 at (0, -4),
 *  - rope of length 3.5 from hook local (0,0) to box local (0, 0.5),
 *  - gravity (0, -10).
 *
 * `limit` is the weight-limit rating; `placement` chooses whether it is
 * recorded on the rope joint or on the hook body.
 */
function buildScene(limit?: number, placement: Placement = "rope", kind: JointKind = "rope"): BuiltScene {
  const world = new World({ gravity: new Vec2(0, -10) });

  const hook = world.createBody({ type: "static", position: new Vec2(0, 0) });
  const box = world.createBody({ type: "dynamic", position: new Vec2(0, -4) });
  box.createFixture(new BoxShape(0.5, 0.5), 2);

  const jointDef: any = {
    bodyA: hook,
    bodyB: box,
    localAnchorA: new Vec2(0, 0),
    localAnchorB: new Vec2(0, 0.5),
  };
  if (kind === "rope") {
    jointDef.maxLength = 3.5;
  } else {
    jointDef.length = 3.5;
  }

  if (limit !== undefined && placement === "rope") {
    jointDef.loadLimit = limit;
  }
  if (limit !== undefined && placement === "hook") {
    // The sign is mounted on the hook body, before the scene is simulated.
    hook.setLoadLimit(limit);
  }

  const joint = world.createJoint(kind === "rope" ? new RopeJoint(jointDef) : new DistanceJoint(jointDef)) as
    | RopeJoint
    | DistanceJoint;

  return { world, hook, box, joint };
}

function countJoints(world: World): number {
  let n = 0;
  for (let j = world.getJointList(); j; j = j.getNext()) {
    n += 1;
  }
  return n;
}

function findStaticHook(world: World) {
  for (let b = world.getBodyList(); b; b = b.getNext()) {
    if (b.isStatic()) {
      return b;
    }
  }
  throw new Error("static hook body not found");
}

function findRopeJoint(world: World): RopeJoint | DistanceJoint {
  for (let j = world.getJointList(); j; j = j.getNext()) {
    return j as RopeJoint | DistanceJoint;
  }
  throw new Error("rope joint not found");
}

function runSteps(world: World, steps = STEPS): void {
  for (let i = 0; i < steps; i += 1) {
    world.step(DT);
  }
}

describe("cleat-hook load limit", () => {
  it("baseline: without a limit the rope holds the box and the tension is 20 up", () => {
    const { world, box, joint } = buildScene();

    // First step: gravity loads the rope with m*g = 2*10 = 20 N.
    world.step(DT);
    const reaction = joint.getReactionForce(1 / DT);
    expect(reaction.x).toBeCloseTo(0, 12);
    expect(reaction.y).toBeCloseTo(20, 12);

    runSteps(world, STEPS - 1);

    expect(box.getPosition().x).toBe(0);
    expect(box.getPosition().y).toBe(-4);
    expect(box.getLinearVelocity().x).toBe(0);
    expect(box.getLinearVelocity().y).toBe(0);
    expect(box.getMass()).toBe(2);
    expect(countJoints(world)).toBe(1);
    expect(box.isAwake()).toBe(false); // the box has fallen asleep
  });

  it("limit 15 on the rope: overload after step 1 releases the rope and the box falls", () => {
    const onBreak = vi.fn();
    const { world, box, joint } = buildScene(15, "rope");
    world.on("break-joint", onBreak);

    // The overloaded step itself is still solved by the rope: after it the
    // box is still at rest at y = -4, and the rope is already gone.
    world.step(DT);
    expect(box.getPosition().y).toBe(-4);
    expect(box.getLinearVelocity().y).toBe(0);
    expect(countJoints(world)).toBe(0);
    expect(joint.isBroken()).toBe(true);
    expect(onBreak).toHaveBeenCalledTimes(1);

    // The next 179 steps are unconstrained free fall.
    runSteps(world, STEPS - 1);

    expect(box.getPosition().y).toBe(FALL_Y);
    expect(box.getLinearVelocity().y).toBe(FALL_VY);
    expect(countJoints(world)).toBe(0); // rope no longer in the field
    expect(box.isAwake()).toBe(true); // the falling box is awake
    expect(box.getMass()).toBe(2); // detaching does not change the mass
  });

  it("limit 30 on the rope: the 20 N tension never exceeds it, the box stays and sleeps", () => {
    const onBreak = vi.fn();
    const { world, box, joint } = buildScene(30, "rope");
    world.on("break-joint", onBreak);

    runSteps(world);

    expect(box.getPosition().y).toBe(-4);
    expect(box.getLinearVelocity().y).toBe(0);
    expect(countJoints(world)).toBe(1); // rope still in the field
    expect(joint.isBroken()).toBe(false);
    expect(onBreak).not.toHaveBeenCalled();
    expect(box.isAwake()).toBe(false);
    expect(box.getMass()).toBe(2);
  });

  it("the threshold is strict: a limit equal to the 20 N tension does not release", () => {
    const { world, box } = buildScene(20, "rope");
    runSteps(world);
    expect(box.getPosition().y).toBe(-4);
    expect(box.getLinearVelocity().y).toBe(0);
    expect(countJoints(world)).toBe(1);
    expect(box.isAwake()).toBe(false);
  });

  it("works with a DistanceJoint as well as a RopeJoint", () => {
    const fall = buildScene(15, "rope", "distance");
    runSteps(fall.world);
    expect(fall.box.getPosition().y).toBe(FALL_Y);
    expect(fall.box.getLinearVelocity().y).toBe(FALL_VY);
    expect(countJoints(fall.world)).toBe(0);

    const hold = buildScene(30, "rope", "distance");
    runSteps(hold.world);
    expect(hold.box.getPosition().y).toBe(-4);
    expect(hold.box.getLinearVelocity().y).toBe(0);
    expect(countJoints(hold.world)).toBe(1);
    expect(hold.box.isAwake()).toBe(false);
  });

  it("accepts the limit through setLoadLimit, the loadLimit property and weightLimit alias", () => {
    const a = buildScene();
    a.joint.setLoadLimit(15);
    runSteps(a.world);
    expect(a.box.getPosition().y).toBe(FALL_Y);
    expect(countJoints(a.world)).toBe(0);

    const b = buildScene();
    (b.joint as any).loadLimit = 15;
    runSteps(b.world);
    expect(b.box.getPosition().y).toBe(FALL_Y);
    expect(countJoints(b.world)).toBe(0);

    const c = buildScene();
    (c.joint as any).weightLimit = 30;
    runSteps(c.world);
    expect(c.box.getPosition().y).toBe(-4);
    expect(countJoints(c.world)).toBe(1);
    expect(c.box.isAwake()).toBe(false);

    const d = buildScene();
    d.hook.setLoadLimit(15);
    runSteps(d.world);
    expect(d.box.getPosition().y).toBe(FALL_Y);
    expect(countJoints(d.world)).toBe(0);

    const e = buildScene();
    (e.hook as any).weightLimit = 30;
    runSteps(e.world);
    expect(e.box.getPosition().y).toBe(-4);
    expect(countJoints(e.world)).toBe(1);
  });

  it("honours a limit recorded in the hook body's userData", () => {
    const { world, box, hook } = buildScene();
    hook.setUserData({ loadLimit: 15 });
    runSteps(world);
    expect(box.getPosition().y).toBe(FALL_Y);
    expect(countJoints(world)).toBe(0);
  });

  it("honours a limit recorded in the joint's userData or via a scene alias key", () => {
    const viaJointData = buildScene();
    viaJointData.joint.setUserData({ weightLimit: 15 });
    runSteps(viaJointData.world);
    expect(viaJointData.box.getPosition().y).toBe(FALL_Y);
    expect(countJoints(viaJointData.world)).toBe(0);

    const world = new World({ gravity: new Vec2(0, -10) });
    const hook = world.createBody({ type: "static", position: new Vec2(0, 0) });
    const box = world.createBody({ type: "dynamic", position: new Vec2(0, -4) });
    box.createFixture(new BoxShape(0.5, 0.5), 2);
    const rope = world.createJoint(
      new RopeJoint({
        bodyA: hook,
        bodyB: box,
        localAnchorA: new Vec2(0, 0),
        localAnchorB: new Vec2(0, 0.5),
        maxLength: 3.5,
        weightLimit: 30,
      } as any),
    );
    runSteps(world);
    expect(box.getPosition().y).toBe(-4);
    expect(box.getLinearVelocity().y).toBe(0);
    expect(countJoints(world)).toBe(1);
    expect(rope.getLoadLimit()).toBe(30);
    expect(box.isAwake()).toBe(false);
  });

  it("the hook never carries a fixture, live or after simulation", () => {
    const { world, hook } = buildScene(30, "hook");
    expect(hook.getFixtureList()).toBeNull();
    runSteps(world);
    expect(hook.getFixtureList()).toBeNull();
  });

  describe("scene graph serialization (write before the lift, read back, then step)", () => {
    function roundTrip(world: World): World {
      const json = Serializer.toJson(world);
      // The scene graph must also survive a plain JSON text round trip.
      const text = JSON.stringify(json);
      const parsed = JSON.parse(text);
      return Serializer.fromJson(parsed);
    }

    it.each([
      [15, "rope", FALL_Y, FALL_VY, true],
      [30, "rope", -4, 0, false],
      [15, "hook", FALL_Y, FALL_VY, true],
      [30, "hook", -4, 0, false],
    ] as Array<[number, Placement, number, number, boolean]>)(
      "limit %s on the %s survives read-back and drives the outcome (y=%s)",
      (limit, placement, expectedY, expectedVy, shouldFall) => {
        // Write the scene graph before any stepping.
        const scene = buildScene(limit, placement);
        expect(scene.hook.getFixtureList()).toBeNull();

        const restored = roundTrip(scene.world);

        // Hook and box are back at their authored positions.
        const hook2 = findStaticHook(restored);
        let box2: any = null;
        for (let b = restored.getBodyList(); b; b = b.getNext()) {
          if (b.isDynamic()) {
            box2 = b;
          }
        }
        expect(box2).not.toBeNull();
        expect(hook2.getPosition().x).toBe(0);
        expect(hook2.getPosition().y).toBe(0);
        expect(box2!.getPosition().x).toBe(0);
        expect(box2!.getPosition().y).toBe(-4);
        // Reading the scene back must not conjure a fixture onto the hook.
        expect(hook2.getFixtureList()).toBeNull();
        expect(box2!.getMass()).toBe(2);

        // Rope length and both anchors read back unchanged.
        const rope2 = findRopeJoint(restored);
        expect(rope2.getType()).toBe("rope-joint");
        expect((rope2 as RopeJoint).getMaxLength()).toBe(3.5);
        expect(rope2.getLocalAnchorA().x).toBe(0);
        expect(rope2.getLocalAnchorA().y).toBe(0);
        expect(rope2.getLocalAnchorB().x).toBe(0);
        expect(rope2.getLocalAnchorB().y).toBe(0.5);

        // The limit follows its storage location.
        if (placement === "rope") {
          expect(rope2.getLoadLimit()).toBe(limit);
          expect(hook2.getLoadLimit()).toBe(Number.POSITIVE_INFINITY);
        } else {
          expect(hook2.getLoadLimit()).toBe(limit);
          expect(rope2.getLoadLimit()).toBe(Number.POSITIVE_INFINITY);
        }

        runSteps(restored);

        expect(box2!.getPosition().y).toBe(expectedY);
        expect(box2!.getLinearVelocity().y).toBe(expectedVy);
        if (shouldFall) {
          expect(countJoints(restored)).toBe(0);
          expect(box2!.isAwake()).toBe(true);
          expect(box2!.getMass()).toBe(2);
        } else {
          expect(countJoints(restored)).toBe(1);
          expect(box2!.isAwake()).toBe(false);
          expect(box2!.getMass()).toBe(2);
          const ropeAfter = findRopeJoint(restored);
          expect((ropeAfter as RopeJoint).getMaxLength()).toBe(3.5);
        }
      },
    );

    it("serializes and restores a DistanceJoint rating and length too", () => {
      const scene = buildScene(15, "rope", "distance");
      const restored = roundTrip(scene.world);
      const joint2 = findRopeJoint(restored) as DistanceJoint;
      expect(joint2.getType()).toBe("distance-joint");
      expect(joint2.getLength()).toBe(3.5);
      expect(joint2.getLoadLimit()).toBe(15);
      runSteps(restored);
      let box2: any = null;
      for (let b = restored.getBodyList(); b; b = b.getNext()) {
        if (b.isDynamic()) {
          box2 = b;
        }
      }
      expect(box2!.getPosition().y).toBe(FALL_Y);
      expect(box2!.getLinearVelocity().y).toBe(FALL_VY);
    });
  });
});
