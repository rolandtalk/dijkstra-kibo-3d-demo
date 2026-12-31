# Kibo-RPC 3D Dijkstra Shortest-Path Demo

Interactive 3D Dijkstra shortest-path simulation inside JAXA's Kibo module (`SafeArea` / `KIZ`) with `Keep-Out-Zone` (`KOZ`) obstacle avoidance.

- **Live URL:** https://dijkstra-kibo.usdollar.win
- **Host:** `ropitwo` (Cloudflare Tunnel · `127.0.0.1:18797`)
- **Repository:** https://github.com/rolandtalk/dijkstra-kibo-3d-demo
- **Base Demo:** https://github.com/rolandtalk/kibo-3d-demo
- **Algorithm Reference:** https://github.com/hamidurrk/Kibo-RPC-Python (`Dijkstra's algorithm simulation in a 3D environment`)
- **Inspired by:** 永慶高中 高二義 第四組 (Yung Ching Senior High School, Class 2-Yi, Group 4)
- **Chat ID:** `dabcdc6f-4e97-4412-b0fd-d2e665a93d5b`

## What's Inside
- **Real 3D Voxel-Grid Dijkstra (`dijkstra.js`)**: 26-neighbor Euclidean shortest-path solver with binary min-heap running in the browser inside the official Kibo-RPC 7th `SafeArea` (`KIZ`).
- **3 Strategy Comparisons:**
  1. **Dijkstra + KOZ** — detours around 3 red `Keep-Out-Zone` obstacle boxes with optimized stop order.
  2. **Dijkstra Free** — same stop order with obstacles off.
  3. **Naive #1 → #10** — sequential order baseline showing `%` distance saved by optimization.
- **Full 3D Int-Ball2 Experience:** Twin glowing blue LED eyes, `Int-Ball2 構造` 8-fan demo with JAXA/NASA photos & 3 YouTube videos, `繁中 / EN / 한국어` toggle, mobile landscape layout, fullscreen blinking button, and bottom-right refresh button.
