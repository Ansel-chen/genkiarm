import { defineConfig } from 'vite'
import { attachServoWebSocketServer } from './servoWebSocketServer.js'

export default defineConfig({
  plugins: [{
    name: 'servo-websocket',
    configureServer(server) { attachServoWebSocketServer(server.httpServer) },
    configurePreviewServer(server) { attachServoWebSocketServer(server.httpServer) },
  }],
  base: '/',
  publicDir: 'public',
  build: {
    outDir: 'dist',
    assetsDir: 'assets'
  }
})
