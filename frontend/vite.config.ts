import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

// In development the voice service runs on :8000; proxy /api to it so the page and
// the voice API share one origin (same as production, where voice_service serves dist/).
export default defineConfig({
  plugins: [react()],
  server: {
    host: "localhost",
    port: 5173,
    proxy: { "/api": { target: "http://localhost:8000", ws: true } },
  },
});
