/*
 * Copyright (C) 2026 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

import { useRef, useEffect } from "preact/hooks";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";

export interface PointCloudData {
  positions: Float32Array;
  colors?: Float32Array;
  pointCount: number;
  frame_id?: string;
}

const VERTEX_SHADER = `
  varying vec3 vColor;
  uniform float pointSizeMeters;
  uniform float screenHeight;
  uniform float fov;

  void main() {
    vColor = color;
    vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
    gl_Position = projectionMatrix * mvPosition;
    float distance = -mvPosition.z;
    float fovRad = fov * 3.14159 / 180.0;
    gl_PointSize = (pointSizeMeters * screenHeight) / (2.0 * tan(fovRad / 2.0) * distance);
    gl_PointSize = clamp(gl_PointSize, 1.0, 64.0);
  }
`;

const FRAGMENT_SHADER = `
  varying vec3 vColor;

  void main() {
    vec2 coord = gl_PointCoord - vec2(0.5);
    if (length(coord) > 0.5) {
      discard;
    }
    gl_FragColor = vec4(vColor, 1.0);
  }
`;

export function PointCloudViewer3D({ data, pointSize = 3 }: { data: PointCloudData | null; pointSize?: number }) {
  const containerRef = useRef<HTMLDivElement>(null);
  const sceneRef = useRef<THREE.Scene | null>(null);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const width = container.clientWidth || 800;
    const height = container.clientHeight || 600;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0b0f14);
    sceneRef.current = scene;

    const camera = new THREE.PerspectiveCamera(50, width / height, 0.1, 10000);
    camera.position.set(10, 10, 10);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setSize(width, height);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    container.appendChild(renderer.domElement);

    scene.add(new THREE.AmbientLight(0xffffff, 0.5));
    const directionalLight = new THREE.DirectionalLight(0xffffff, 0.5);
    directionalLight.position.set(10, 10, 10);
    scene.add(directionalLight);
    scene.add(new THREE.AxesHelper(5));
    scene.add(new THREE.GridHelper(10, 10, 0x444444, 0x222222));

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.05;
    controls.screenSpacePanning = false;
    controls.minDistance = 1;
    controls.maxDistance = 1000;

    let animId = 0;
    const animate = () => {
      animId = requestAnimationFrame(animate);
      controls.update();
      renderer.render(scene, camera);
    };
    animate();

    const resizeObserver = new ResizeObserver(() => {
      const w = container.clientWidth;
      const h = container.clientHeight;
      renderer.setSize(w, h);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    });
    resizeObserver.observe(container);

    return () => {
      resizeObserver.disconnect();
      if (animId) cancelAnimationFrame(animId);
      controls.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, []);

  useEffect(() => {
    const scene = sceneRef.current;
    if (!data || !scene) return;

    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.Float32BufferAttribute(data.positions, 3));

    if (data.colors && data.colors.length > 0) {
      geometry.setAttribute("color", new THREE.Float32BufferAttribute(data.colors, 3));
    } else {
      const colors = new Float32Array(data.positions.length);
      for (let i = 0; i < colors.length; i += 3) {
        colors[i] = 0.376;
        colors[i + 1] = 0.647;
        colors[i + 2] = 0.980;
      }
      geometry.setAttribute("color", new THREE.Float32BufferAttribute(colors, 3));
    }

    geometry.computeBoundingBox();

    const material = new THREE.ShaderMaterial({
      vertexShader: VERTEX_SHADER,
      fragmentShader: FRAGMENT_SHADER,
      uniforms: {
        pointSizeMeters: { value: pointSize },
        screenHeight: { value: containerRef.current?.clientHeight || 600 },
        fov: { value: 50 },
      },
      vertexColors: true,
    });

    const points = new THREE.Points(geometry, material);
    // Align ROS Z-up with Three.js Y-up.
    points.rotation.x = -Math.PI / 2;

    scene.add(points);

    return () => {
      scene.remove(points);
      geometry.dispose();
      material.dispose();
    };
  }, [data, pointSize]);

  return (
    <div id="pcView" style={{ width: "100%", height: "100%", position: "relative" }}>
      <div ref={containerRef} style={{ width: "100%", height: "100%" }} />
      {data && (
        <div
          style={{
            position: "absolute",
            bottom: 10,
            left: 10,
            padding: "8px 12px",
            background: "rgba(0, 0, 0, 0.7)",
            color: "#fff",
            borderRadius: 4,
            fontSize: 11,
            fontFamily: "monospace",
          }}
        >
          <div>Points: {data.pointCount.toLocaleString()}</div>
          {data.frame_id && <div>Frame: {data.frame_id}</div>}
        </div>
      )}
    </div>
  );
}
