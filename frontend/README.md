# Drone Path Planning Frontend

This directory contains the React, TypeScript, Vite, and Tailwind CSS frontend for the AI Drone Path Planning application.

## Development

Install dependencies:

```powershell
npm install
```

Start the development server:

```powershell
npm run dev
```

The frontend expects the FastAPI backend at `http://127.0.0.1:8000`. Vite proxies `/api` requests to that server.

## Production Build

```powershell
npm run build
```

The generated `dist/` directory is served by FastAPI when the backend starts.

## Commands

```powershell
npm run dev      # Start development server
npm run build    # Type-check and create a production build
npm run lint     # Run Oxlint
npm run preview  # Preview the production build
```

## Main Files

- `src/App.tsx` — dashboard layout and mission controls
- `src/api.ts` — FastAPI request functions
- `src/components/MissionMap.tsx` — pan-and-zoom map and live drone marker
- `src/types.ts` — API and application types
- `src/index.css` — Tailwind and custom styles
- `vite.config.ts` — Vite and API proxy configuration
