# JUMBLEQ Public Website

This directory contains the Astro-based public website for JUMBLEQ.

## Development

Requires Node.js 24 and pnpm 11.

```bash
pnpm install
pnpm dev
pnpm build
```

## Combined site

The product pages use the root of `https://mixer.jumbleq.io` and link to `/configurator/`. The Astro development server serves only the product pages.

To preview both sites locally, run `pnpm build` in `Site/` and `npm ci` followed by `npm run build` in a checkout of [JUMBLEQ-Configurator](https://github.com/yamamo2shun1/JUMBLEQ-Configurator). Copy its complete `out/configurator/` directory into `Site/dist/`, preserving `_next/`. Then run the following commands from `Site/`.

```bash
node scripts/check-configurator.mjs
pnpm preview
```

## GitHub Pages

The [Pages workflow](../.github/workflows/pages.yml) builds the latest Configurator commit whose `static.yml` push run on `main` succeeded. It checks out that exact revision and rebuilds the static files from the lockfile so deployment does not depend on artifact retention. It records the selected commit in `/configurator/revision.txt`.

Pull requests build and verify the combined site without publishing. Merging site or workflow changes to `main` publishes the combined site. A scheduled check at minutes 13 and 43 of each hour publishes only when the tested Configurator revision differs from the published one. For an immediate refresh, run the Pages workflow manually on `main`. This also restores the revision file if it is missing.

If the revision lookup or either build fails, the existing deployment stays online. The legacy Configurator host and redirects are managed separately.
