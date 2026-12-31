# ROS 2 Viewer App (UI)

Editable sources (`src/*.ts(x)`) built into a single self-contained `index.html` for the `ros2_viewer_app` MCP App resource.

## Commands
- `npm install`
- `npm run build` — bundles `src/app.tsx` into `index.html` from `index.template.html`
- `npm run typecheck` — runs `tsc --noEmit`
- `npm test` — runs jsdom viewer tests and the randomized `src/stream-session.ts` test (`SEED=<n>` replays one sequence)
