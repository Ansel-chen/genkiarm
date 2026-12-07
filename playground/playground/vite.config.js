import { defineConfig } from 'vite'
import { attachHardwareServer } from './hardwareServer.js'
import { attachServoWebSocketServer } from './servoWebSocketServer.js'

function configureServoServer(server) {
  attachServoWebSocketServer(server.httpServer);
  const {teachingPreview} = attachHardwareServer(server.httpServer);
  server.middlewares.use('/teaching-preview.jpg', teachingPreview);
}

export default defineConfig({
  server: {
    watch: {
      // Episode images and LeRobot datasets are runtime data, not frontend sources.
      ignored: ['**/teaching_recordings/**'],
    },
  },
  plugins: [{
    name: 'servo-websocket',
    configureServer: configureServoServer,
    configurePreviewServer: configureServoServer,
  }],
  base: '/',
  publicDir: 'public',
  build: {
    outDir: 'dist',
    assetsDir: 'assets'
  }
})
