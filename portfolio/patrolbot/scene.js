// © 2026 Akhil Mavallapalli. AGPL-3.0-only with attribution terms, see NOTICE.md.
import { INK } from "../../js/kit/index.js";

/** A small walled room, a disc robot driving a loop, and its spinning lidar. */
export function build(s) {
  s.floor(16, 10, INK.stoneLight, INK.stone);
  s.sign("PATROLBOT", 0, 2, -4, { cell: 0.2 });
  // walls of the room
  s.prop(0, 0, -3, (box) => box(0, 0, 0, 12, 1.2, 0.3, INK.stone));
  s.prop(-6, 0, 0, (box) => box(0, 0, 0, 0.3, 1.2, 6, INK.stone));
  s.prop(6, 0, 0, (box) => box(0, 0, 0, 0.3, 1.2, 6, INK.stone));
  // robot body and lidar
  const robot = s.prop(0, 0, 0, (box) => {
    box(0, 0, 0, 1.2, 0.4, 1.2, INK.sky);
    box(0.5, 0.4, 0, 0.3, 0.15, 0.2, INK.coral);
  });
  const lidar = s.prop(0, 0.4, 0, (box) => box(0, 0, 0, 0.35, 0.25, 0.35, INK.coral));
  s.animate((t) => {
    const a = t * 0.4;
    robot.position.x = lidar.position.x = 3 * Math.cos(a);
    robot.position.z = lidar.position.z = 1.5 * Math.sin(a);
    robot.rotation.y = -a - Math.PI / 2;
    lidar.rotation.y = t * 6;
  });
}
