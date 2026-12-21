// © 2026 Akhil Mavallapalli. AGPL-3.0-only with attribution terms, see NOTICE.md.
/** PatrolBot chapter. Copy this folder to PortfolioWebsite/drafts/patrolbot, then to evidence/ when ready. */
export default {
  order: 100,
  pill: "PatrolBot",
  title: "A robot that maps an unknown building by tracking its own uncertainty",
  body: "A lidar robot keeps a probabilistic map, picks where to look next, plans with A* and follows the path with pure pursuit. One interface runs the same research code in MuJoCo or in Gazebo through ROS 2.",
  hire: "Explores 95% of three benchmark worlds, with every run logged and reproducible from a seed.",
  skills: ["Python", "MuJoCo", "ROS 2", "Gazebo", "Probabilistic robotics", "Path planning"],
  links: [{ href: "./", label: "Project page" }],
  pages: [
    { title: "How it works", body: "Bayesian log-odds occupancy grid, frontier or information-gain goal selection, A* on an inflated map, pure-pursuit control." },
    { title: "Honest limits", body: "Poses come from odometry, not SLAM yet. With three seeds the two explorers are not yet separable." },
  ],
  form: "explorer",
  color: 0x7dd3c0,
  island: { radius: 20, front: 12 },
  classic: { order: 100, date: "2026", featured: false },
  topic: "robot exploration under uncertainty",
  teaser: "A robot that decides where to look by how unsure it is",
};
