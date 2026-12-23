import { defineConfig } from "astro/config";
import sitemap from "@astrojs/sitemap";

export default defineConfig({
  site: "https://mixer.jumbleq.io",
  base: "/",
  output: "static",
  integrations: [sitemap()],
  redirects: {
    "/en": "/",
  },
});
