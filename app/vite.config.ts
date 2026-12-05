import react from "@vitejs/plugin-react";
import { defineConfig } from "vite";

// One band above llm-menu (8890/8891) and local_ai/benchmark (8790/8791).
export default defineConfig({
  plugins: [react()],
  server: {
    port: 8892,
    strictPort: true,
    proxy: { "/api": "http://127.0.0.1:8893" },
  },
  build: { outDir: "dist/client", emptyOutDir: true },
});
