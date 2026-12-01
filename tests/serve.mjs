#!/usr/bin/env node
/* Minimal static dev server for Topology Optimization & DfM Lab.
   Maps /fonts/ and /design/ from the sibling xallace.github.io clone if present.
   Run: node tests/serve.mjs [port] */
import http from 'node:http';
import { readFileSync, existsSync, statSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const appDir = path.resolve(here, '..');
const hubDir = path.resolve(appDir, '..', 'xallace.github.io');
const port = Number(process.argv[2] || 4173);

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.woff2': 'font/woff2',
  '.woff': 'font/woff',
  '.ttf': 'font/ttf',
  '.dxf': 'application/dxf'
};

const server = http.createServer((req, res) => {
  const pathname = decodeURIComponent(new URL(req.url, 'http://localhost').pathname);
  const useHub = (pathname.startsWith('/fonts/') || pathname.startsWith('/design/')) && existsSync(hubDir);
  const base = useHub ? hubDir : appDir;
  let filePath = path.join(base, pathname === '/' ? 'index.html' : pathname);
  if (!filePath.startsWith(base)) {
    res.writeHead(403).end('Forbidden');
    return;
  }
  if (existsSync(filePath) && statSync(filePath).isDirectory()) {
    filePath = path.join(filePath, 'index.html');
  }
  if (!existsSync(filePath)) {
    res.writeHead(404).end('Not Found');
    return;
  }
  const ext = path.extname(filePath).toLowerCase();
  res.writeHead(200, { 'Content-Type': MIME[ext] || 'application/octet-stream' });
  res.end(readFileSync(filePath));
});

server.listen(port, '127.0.0.1', () => {
  console.log(`Topology Optimization & DfM Lab serving at http://127.0.0.1:${port}/`);
});
