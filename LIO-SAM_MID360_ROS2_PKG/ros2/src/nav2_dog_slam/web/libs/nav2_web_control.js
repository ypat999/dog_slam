    // === 侧边栏折叠逻辑 ===
    let sidebarCollapsed = false;

    function toggleSidebar() {
      sidebarCollapsed = !sidebarCollapsed;
      const panel = document.getElementById('control-panel');
      const btn = document.getElementById('toggle-sidebar-btn');
      if (sidebarCollapsed) {
        panel.classList.add('collapsed');
        btn.classList.add('collapsed');
        btn.innerHTML = '▶';
        btn.title = '展开侧边栏';
        document.body.classList.add('sidebar-collapsed');
      } else {
        panel.classList.remove('collapsed');
        btn.classList.remove('collapsed');
        btn.innerHTML = '◀';
        btn.title = '收起侧边栏';
        document.body.classList.remove('sidebar-collapsed');
      }
      // 触发resize以重新适配地图Canvas
      window.dispatchEvent(new Event('resize'));
    }

    // === 配置部分 ===
    let ROSBRIDGE_SERVER_IP = localStorage.getItem('ros_hostname') || location.hostname; // 优先使用本地存储的主机名
    const ROSBRIDGE_SERVER_PORT = 9090;

    // 机器人命名空间配置（默认 /rkbot，支持空输入表示无命名空间）
    let ROBOT_NAMESPACE = '/rkbot';
    // ns() 辅助函数：拼接命名空间前缀，命名空间为空时返回原始路径
    function ns(path) { return ROBOT_NAMESPACE ? ROBOT_NAMESPACE + path : path; }
    // nsFrame() 辅助函数：拼接命名空间到 frame_id（不含前导斜杠，如 rkbot/map）
    function nsFrame(frame) { return ROBOT_NAMESPACE ? ROBOT_NAMESPACE.substring(1) + '/' + frame : frame; }

    // 根据命名空间动态计算的话题/服务名称
    let MAP_TOPIC = ns('/map');
    let ROBOT_FRAME = nsFrame('base_link');
    let AMCL_POSE_TOPIC = ns('/amcl_pose'); // AMCL发布的定位话题
    let PCL_POSE_TOPIC = ns('/pcl_pose'); // 3D定位(PCL)发布的定位话题
    let CMD_TOPIC = ns('/cmd_vel');
    let GOAL_TOPIC = ns('/goal_pose');
    let INITIAL_POSE_TOPIC = ns('/initialpose');
    let SCAN_TOPIC = ns('/scan'); // 激光扫描话题
    let TF_TOPIC = '/tf'; // TF话题始终在全局命名空间
    let PLAN_TOPIC = ns('/plan');
    let FOOTPRINT_TOPIC = ns('/global_costmap/published_footprint');
    let LOCAL_COSTMAP_TOPIC = ns('/local_costmap/costmap');
  // 位置源选择：'super_lio' 或 'amcl'
  let positionSource = 'amcl'; // 默认使用AMCL定位信息
    
  // TF变换相关变量
  let mapToOdomTransform = null; // map->odom的变换
  let lastMapToOdomUpdate = 0; // 上次更新map->odom的时间
  const MAP_TO_ODOM_UPDATE_INTERVAL = 5000; // 5秒更新一次map->odom变换
    
  // 地图颜色配置
    let mapColors = {
      obstacle: '#000000',        // 障碍物颜色 (默认黑色)
      possibleObstacle: '#444444', // 可能障碍物颜色
      unknown: '#cccccc',         // 未知区域颜色
      free: '#ffffff'             // 自由空间颜色
    };
    
    // 地图渲染相关变量
    let canvas, ctx;              // 地图 Canvas
    let laserCanvas, laserCtx;    // 激光 Canvas
    let currentMap = null;
    let robotPosition = { x: 0, y: 0, theta: 0 }; // 添加theta表示机器人朝向
    let goalPosition = null;
    let initialPosePosition = null;
    let laserScanData = null; // 激光扫描数据
    let showLaserScan = true;  // 是否显示激光扫描数据（默认开启）
    let showLocalCostmap = false; // 是否显示 local_costmap（默认关闭）
    let scanTopicObj = null;    // scan订阅句柄，toggle时用于unsubscribe
    let costmapTopicObj = null; // costmap订阅句柄，toggle时用于unsubscribe
    let lastLocalCostmap = null; // 最新的 local_costmap 数据
    let scale = 1.0; // 缩放比例
    let offsetX = 0; // 偏移量X
    let offsetY = 0; // 偏移量Y
    let isDragging = false;
    let lastMouseX = 0;
    let lastMouseY = 0;
    let ros = null; // ROS连接对象
    
    // 性能优化：离屏Canvas缓存
    let mapCacheCanvas = null;
    let mapCacheCtx = null;
    let mapCacheValid = false;
    let lastDrawTime = 0;
    let drawRequestPending = false;
    let wheelTimeout = null; // 滚轮防抖
    let directionAnimationFrame = null; // 方向线动画帧
    let cacheRebuildTimeout = null; // 缓存重建防抖
    let mapCacheWorker = null; // Web Worker
    let isWorkerProcessing = false; // Worker是否正在处理
    let isProcessingMap = false; // 是否正在处理地图数据
    let pendingMapData = null; // 待处理的最新地图数据
    let pendingMapReceiveTime = 0; // 待处理地图数据的接收时间
    
    // 地图接收超时检测
    let mapWaitStartTime = 0;       // 开始等待地图的时间戳
    let mapWaitTimedOut = false;    // 是否已超时
    const MAP_WAIT_TIMEOUT_MS = 120000; // 120秒超时（6000x2000大图JSON序列化需30-50秒）
    
    // 独立渲染：地图和激光点云使用不同的渲染循环
    let mapRenderPending = false; // 地图渲染待处理
    let laserRenderPending = false; // 激光渲染待处理
    let lastLaserScanData = null; // 最新的激光数据
    let lastPlanPath = null; // 最新的路径规划数据
    let lastFootprint = null; // 最新的机器人足迹数据
    
    // 初始化Canvas
    function initCanvas() {
      // 初始化地图 Canvas
      canvas = document.getElementById('map-canvas');
      ctx = canvas.getContext('2d');
      
      // 初始化激光 Canvas
      laserCanvas = document.getElementById('laser-canvas');
      laserCtx = laserCanvas.getContext('2d');
      
      // 确保激光Canvas不会拦截鼠标事件，让点击事件穿透到地图Canvas
      laserCanvas.style.pointerEvents = 'none';
      
      // 设置Canvas大小为地图容器的完整大小
      const mapContainer = document.getElementById('map-container');
      canvas.width = mapContainer.clientWidth;
      canvas.height = mapContainer.clientHeight;
      laserCanvas.width = mapContainer.clientWidth;
      laserCanvas.height = mapContainer.clientHeight;
      
      // 添加鼠标事件处理 - 只添加到地图Canvas，激光Canvas不拦截事件
      canvas.addEventListener('wheel', handleWheel);
      canvas.addEventListener('click', handleCanvasClick);
    }

    // 更新主机名
    function updateHostname() {
      const hostnameInput = document.getElementById('hostname-input');
      const newHostname = hostnameInput.value.trim();
      
      if (newHostname === '') {
        ROSBRIDGE_SERVER_IP = location.hostname;
        localStorage.removeItem('ros_hostname'); // 清除本地存储
        alert('已重置为当前主机名：' + location.hostname + '\n设置已保存，刷新页面后生效');
      } else {
        ROSBRIDGE_SERVER_IP = newHostname;
        localStorage.setItem('ros_hostname', newHostname); // 保存到本地存储
        alert('已更新主机名为：' + newHostname + '\n设置已保存，刷新页面后生效');
      }
      
      // 更新输入框显示
      hostnameInput.value = ROSBRIDGE_SERVER_IP === location.hostname ? '' : ROSBRIDGE_SERVER_IP;
      
      console.log('ROS主机名已更新为：', ROSBRIDGE_SERVER_IP);
      
      // 显示重新连接提示
      document.getElementById('conn-status').innerHTML = "🔄 需要刷新页面";
      document.getElementById('conn-status').style.color = "#ffa500";
    }

    // 初始化主机名输入框
    function initHostnameInput() {
      const hostnameInput = document.getElementById('hostname-input');
      const savedHostname = localStorage.getItem('ros_hostname');
      
      if (savedHostname) {
        // 如果有保存的主机名，显示它
        hostnameInput.value = savedHostname;
      } else if (ROSBRIDGE_SERVER_IP !== location.hostname) {
        // 如果当前主机名不是默认的，显示当前主机名
        hostnameInput.value = ROSBRIDGE_SERVER_IP;
      } else {
        // 否则留空（使用默认主机名）
        hostnameInput.value = '';
      }
    }

    // 更新命名空间
    function updateNamespace() {
      const namespaceInput = document.getElementById('namespace-input');
      const newNamespace = namespaceInput.value.trim();
      
      if (newNamespace === '') {
        // 留空表示不设命名空间
        ROBOT_NAMESPACE = '';
        localStorage.removeItem('robot_namespace');
        alert('已设置为不使用命名空间\n设置已保存，刷新页面后生效');
      } else {
        // 确保命名空间以 / 开头（用户输入 rkbot 也转为 /rkbot）
        ROBOT_NAMESPACE = newNamespace.startsWith('/') ? newNamespace : '/' + newNamespace;
        localStorage.setItem('robot_namespace', ROBOT_NAMESPACE);
        alert('已更新命名空间为：' + ROBOT_NAMESPACE + '\n设置已保存，刷新页面后生效');
      }
      
      // 更新输入框显示
      namespaceInput.value = ROBOT_NAMESPACE;
      
      console.log('机器人命名空间已更新为：', ROBOT_NAMESPACE || '(无命名空间)');
    }

    // 初始化命名空间输入框
    function initNamespaceInput() {
      const namespaceInput = document.getElementById('namespace-input');
      const savedNamespace = localStorage.getItem('robot_namespace');
      
      if (savedNamespace !== null) {
        // 如果有保存的命名空间（包括空字符串），使用它
        namespaceInput.value = savedNamespace;
        ROBOT_NAMESPACE = savedNamespace;
      } else {
        // 否则使用默认命名空间 /rkbot
        namespaceInput.value = '/rkbot';
        ROBOT_NAMESPACE = '/rkbot';
      }
      
      // 重新计算所有话题名称
      refreshTopicNames();
      
      console.log('命名空间初始化完成：', ROBOT_NAMESPACE || '(无命名空间)');
    }
    
    // 根据当前命名空间刷新话题名称
    function refreshTopicNames() {
      MAP_TOPIC = ns('/map');
      ROBOT_FRAME = nsFrame('base_footprint');
      AMCL_POSE_TOPIC = ns('/amcl_pose');
      PCL_POSE_TOPIC = ns('/pcl_pose');
      CMD_TOPIC = ns('/cmd_vel');
      GOAL_TOPIC = ns('/goal_pose');
      INITIAL_POSE_TOPIC = ns('/initialpose');
      SCAN_TOPIC = ns('/scan');
      PLAN_TOPIC = ns('/plan');
      FOOTPRINT_TOPIC = ns('/global_costmap/published_footprint');
      LOCAL_COSTMAP_TOPIC = ns('/local_costmap/costmap');
    }
    
    // 处理鼠标滚轮缩放
    function handleWheel(event) {
      event.preventDefault();
      
      // 清除之前的定时器
      if (wheelTimeout) {
        clearTimeout(wheelTimeout);
      }
      
      // 获取鼠标在Canvas中的位置
      const rect = canvas.getBoundingClientRect();
      const mouseX = event.clientX - rect.left;
      const mouseY = event.clientY - rect.top;
      
      // 缩放前的鼠标世界坐标
      const worldX = (mouseX - offsetX) / scale;
      const worldY = (mouseY - offsetY) / scale;
      
      // 调整缩放比例（无硬限制，自由缩放）
      const delta = event.deltaY > 0 ? 0.9 : 1.1;
      scale *= delta;
      
      // 调整偏移量，使鼠标指向的点保持不变
      offsetX = mouseX - worldX * scale;
      offsetY = mouseY - worldY * scale;
      
      // 防抖：延迟绘制，避免频繁重绘
      wheelTimeout = setTimeout(() => {
        drawMap();
      }, 16); // 约60fps
    }
    

    
    // 二次点击相关变量
    let firstClickPosition = null; // 第一次点击的位置（Canvas坐标）
    let firstClickWorldPosition = null; // 第一次点击的世界坐标
    let isWaitingForSecondClick = false; // 是否等待第二次点击
    let tempMarkerElement = null; // 临时标记元素
    
    // 处理Canvas点击事件（二次点击模式）
    function handleCanvasClick(event) {
      const rect = canvas.getBoundingClientRect();
      const mouseX = event.clientX - rect.left;
      const mouseY = event.clientY - rect.top;
      
      // 转换为地图坐标（相对于origin）
      const originX = currentMap ? currentMap.info.origin.position.x : 0;
      const originY = currentMap ? currentMap.info.origin.position.y : 0;
      const worldX = (mouseX - offsetX) / scale + originX;
      const worldY = (offsetY - mouseY) / scale + originY;
      
      // 检查坐标是否在有效范围内（origin可能为负数）
      if (currentMap) {
        const mapWidth = currentMap.info.width * currentMap.info.resolution;
        const mapHeight = currentMap.info.height * currentMap.info.resolution;
        const minX = originX;
        const maxX = originX + mapWidth;
        const minY = originY;
        const maxY = originY + mapHeight;
        
        if (worldX < minX || worldX > maxX || worldY < minY || worldY > maxY) {
          return; // 点击在地图范围外，忽略
        }
      }
      
      // 如果正在等待第二次点击
      if (isWaitingForSecondClick && firstClickPosition) {
        // 计算方向角度
        const dx = worldX - firstClickWorldPosition.x;
        const dy = worldY - firstClickWorldPosition.y;
        const angle = Math.atan2(dy, dx);
        
        // 根据当前模式决定是设置目标点还是初始点
        if (window.settingInitialPose) {
          publishInitialPose(firstClickWorldPosition.x, firstClickWorldPosition.y, angle);
          window.settingInitialPose = false;
          canvas.style.cursor = 'default';
          
          // 恢复按钮状态
          const setInitialPoseButton = document.querySelector('button[onclick="setInitialPose()"]');
          if (setInitialPoseButton) {
            setInitialPoseButton.textContent = '设置初始点';
            setInitialPoseButton.onclick = setInitialPose;
          }
        } else {
          publishGoal(firstClickWorldPosition.x, firstClickWorldPosition.y, angle);
        }
        
        // 清除临时标记
        removeTempMarker();
        
        // 重置状态
        isWaitingForSecondClick = false;
        firstClickPosition = null;
        firstClickWorldPosition = null;
        
        // 重绘地图以清除方向线
        drawMap();
        
        return;
      }
      
      // 第一次点击
      if (window.settingInitialPose) {
        // 设置初始点模式
        firstClickPosition = { x: mouseX, y: mouseY };
        firstClickWorldPosition = { x: worldX, y: worldY };
        isWaitingForSecondClick = true;
        
        // 显示临时标记
        showTempMarker(mouseX, mouseY, '#ff8800');
        showMessage('已记录位置，请点击第二点确定方向');
      } else {
        // 正常模式 - 设置目标点
        firstClickPosition = { x: mouseX, y: mouseY };
        firstClickWorldPosition = { x: worldX, y: worldY };
        isWaitingForSecondClick = true;
        
        // 显示临时标记
        showTempMarker(mouseX, mouseY, '#00ff00');
        showMessage('已记录位置，请点击第二点确定方向');
      }
    }
    
    // 显示临时标记
    function showTempMarker(x, y, color) {
      removeTempMarker(); // 先清除之前的标记
      
      tempMarkerElement = document.createElement('div');
      tempMarkerElement.style.position = 'absolute';
      tempMarkerElement.style.width = '16px';
      tempMarkerElement.style.height = '16px';
      tempMarkerElement.style.backgroundColor = color;
      tempMarkerElement.style.borderRadius = '50%';
      tempMarkerElement.style.transform = 'translate(-50%, -50%)';
      tempMarkerElement.style.zIndex = '20';
      tempMarkerElement.style.border = '2px solid #ffffff';
      tempMarkerElement.style.pointerEvents = 'none';
      tempMarkerElement.style.left = x + 'px';
      tempMarkerElement.style.top = y + 'px';
      
      document.getElementById('map-container').appendChild(tempMarkerElement);
    }
    
    // 移除临时标记
    function removeTempMarker() {
      if (tempMarkerElement) {
        tempMarkerElement.remove();
        tempMarkerElement = null;
      }
    }
    
    // 重置缩放和偏移
    function resetZoom() {
      if (currentMap) {
        // 计算合适的缩放比例，与地图初始加载时保持一致
        const mapWidthMeters = currentMap.info.width * currentMap.info.resolution;
        const mapHeightMeters = currentMap.info.height * currentMap.info.resolution;
        
        const scaleX = canvas.width / mapWidthMeters * 0.95;
        const scaleY = canvas.height / mapHeightMeters * 0.95;
        scale = Math.min(scaleX, scaleY);
      } else {
        scale = 1.0; // 如果地图未加载，使用默认值
      }
      
      offsetX = 0; // 原点设在左边界
      offsetY = canvas.height; // 原点设在下边界
      drawMap();
    }
    
    // 放大（以画布中心为锚点，无硬限制）
    function zoomIn() {
      const centerX = canvas.width / 2;
      const centerY = canvas.height / 2;
      const worldX = (centerX - offsetX) / scale;
      const worldY = (centerY - offsetY) / scale;
      scale = scale * 1.3;
      offsetX = centerX - worldX * scale;
      offsetY = centerY - worldY * scale;
      drawMap();
    }
    
    // 缩小（以画布中心为锚点，无硬限制）
    function zoomOut() {
      const centerX = canvas.width / 2;
      const centerY = canvas.height / 2;
      const worldX = (centerX - offsetX) / scale;
      const worldY = (centerY - offsetY) / scale;
      scale = scale * 0.7;
      offsetX = centerX - worldX * scale;
      offsetY = centerY - worldY * scale;
      drawMap();
    }
    
    // 平移步长（画布宽高的15%）
    function getPanStep() {
      return Math.min(canvas.width, canvas.height) * 0.15;
    }
    
    // 上移地图（无视边界）
    function panUp() {
      offsetY -= getPanStep();
      drawMap();
    }
    
    // 下移地图（无视边界）
    function panDown() {
      offsetY += getPanStep();
      drawMap();
    }
    
    // 左移地图（无视边界）
    function panLeft() {
      offsetX -= getPanStep();
      drawMap();
    }
    
    // 右移地图（无视边界）
    function panRight() {
      offsetX += getPanStep();
      drawMap();
    }
    
    // 居中复位到机器人位置
    function resetViewCenter() {
      if (!currentMap) {
        scale = 1.0;
        offsetX = 0;
        offsetY = canvas.height;
        drawMap();
        return;
      }
      const originX = currentMap.info.origin.position.x;
      const originY = currentMap.info.origin.position.y;
      offsetX = (canvas.width / 2) - (robotPosition.x - originX) * scale;
      offsetY = (canvas.height / 2) + (robotPosition.y - originY) * scale;
      drawMap();
    }
    
    // 创建或更新地图缓存
    function updateMapCache() {
      if (!currentMap) return;
      
      const info = currentMap.info;
      const data = currentMap.data;
      
      // 计算目标缓存尺寸（如果地图太大则预缩放）
      const MAX_CACHE_SIZE = 8192;
      const maxDimension = Math.max(info.width, info.height);
      let targetWidth = info.width;
      let targetHeight = info.height;
      
      if (maxDimension > MAX_CACHE_SIZE) {
        const scaleFactor = MAX_CACHE_SIZE / maxDimension;
        targetWidth = Math.round(info.width * scaleFactor);
        targetHeight = Math.round(info.height * scaleFactor);
      }
      
      // 创建离屏Canvas（如果不存在或尺寸不匹配）
      // 注意：Canvas 大小使用目标缓存尺寸，不是原始地图尺寸
      if (!mapCacheCanvas || mapCacheCanvas.width !== targetWidth || mapCacheCanvas.height !== targetHeight) {
        mapCacheCanvas = document.createElement('canvas');
        mapCacheCanvas.width = targetWidth;
        mapCacheCanvas.height = targetHeight;
        mapCacheCtx = mapCacheCanvas.getContext('2d');
        mapCacheValid = false;
      }
      
      // 如果缓存无效，重新生成
      if (!mapCacheValid) {
        // 性能优化：使用 Web Worker 在后台线程处理
        rebuildMapCacheAsync(info, data);
      }
    }
    
    // 异步重建地图缓存，使用 Web Worker 在后台线程处理
    function rebuildMapCacheAsync(info, data) {
      // 如果 Worker 已经在处理，先终止它
      if (isWorkerProcessing && mapCacheWorker) {
        mapCacheWorker.terminate();
        isWorkerProcessing = false;
      }
      
      // 创建新的 Worker
      mapCacheWorker = new Worker('libs/map_cache_worker.js');
      isWorkerProcessing = true;
      
      const startTime = performance.now();
      
      mapCacheWorker.onmessage = function(e) {
        const { pixels, width, height, originalWidth, originalHeight, scaleFactor, processTime } = e.data;
        
        // 保存缩放信息用于后续坐标转换
        window.mapCacheScaleFactor = scaleFactor;
        window.mapCacheOriginalWidth = originalWidth;
        window.mapCacheOriginalHeight = originalHeight;
        window.mapCacheWidth = width;
        window.mapCacheHeight = height;
        
        // 创建或调整缓存 Canvas 大小
        if (!mapCacheCanvas || mapCacheCanvas.width !== width || mapCacheCanvas.height !== height) {
          mapCacheCanvas = document.createElement('canvas');
          mapCacheCanvas.width = width;
          mapCacheCanvas.height = height;
          mapCacheCtx = mapCacheCanvas.getContext('2d');
        }
        
        // 创建 ImageData 并填充像素数据
        const imageData = mapCacheCtx.createImageData(width, height);
        imageData.data.set(pixels);
        
        // 将处理好的数据绘制到缓存 Canvas
        mapCacheCtx.putImageData(imageData, 0, 0);
        mapCacheValid = true;
        isWorkerProcessing = false;
        
        const endTime = performance.now();
        console.log(`地图缓存重建完成: ${originalWidth}x${originalHeight} -> ${width}x${height}像素, Worker处理:${processTime.toFixed(1)}ms, 总耗时:${(endTime - startTime).toFixed(1)}ms`);
        
        // 触发重绘以显示新缓存
        drawMap();
        
        // 清理 Worker
        mapCacheWorker.terminate();
        mapCacheWorker = null;
      };
      
      mapCacheWorker.onerror = function(error) {
        console.error('Web Worker 错误:', error);
        isWorkerProcessing = false;
        mapCacheWorker = null;
        // 出错时回退到主线程处理
        rebuildMapCacheMainThread(info, data);
      };
      
      // 发送数据到 Worker
      // 使用 Transferable Objects 避免复制大数据
      const mapDataArray = new Int8Array(data.length);
      for (let i = 0; i < data.length; i++) {
        mapDataArray[i] = data[i];
      }
      
      mapCacheWorker.postMessage({
        mapData: mapDataArray,
        width: info.width,
        height: info.height,
        colors: mapColors,
        resolution: info.resolution
      }, [mapDataArray.buffer]);
    }
    
    // 主线程处理（Web Worker 失败时的回退方案）
    function rebuildMapCacheMainThread(info, data) {
      console.log('使用主线程处理地图缓存...');
      const startTime = performance.now();
      const imageData = mapCacheCtx.createImageData(info.width, info.height);
      const pixels = imageData.data;
      
      const obstacleColor = hexToRgb(mapColors.obstacle);
      const possibleObstacleColor = hexToRgb(mapColors.possibleObstacle);
      const unknownColor = hexToRgb(mapColors.unknown);
      const freeColor = hexToRgb(mapColors.free);
      
      // 分块处理，避免阻塞主线程太久
      const totalPixels = info.width * info.height;
      const batchSize = 100000; // 每批处理10万个像素
      let processedPixels = 0;
      
      function processBatch() {
        const batchStart = processedPixels;
        const batchEnd = Math.min(batchStart + batchSize, totalPixels);
        
        for (let i = batchStart; i < batchEnd; i++) {
          const row = Math.floor(i / info.width);
          const col = i % info.width;
          const flippedRow = info.height - 1 - row;
          const dataIndex = flippedRow * info.width + col;
          const value = data[dataIndex];
          const pixelIndex = i * 4;
          
          let color;
          if (value === -1) {
            color = unknownColor;
          } else if (value > 50) {
            color = obstacleColor;
          } else if (value > 0) {
            color = possibleObstacleColor;
          } else {
            color = freeColor;
          }
          
          pixels[pixelIndex] = color.r;
          pixels[pixelIndex + 1] = color.g;
          pixels[pixelIndex + 2] = color.b;
          pixels[pixelIndex + 3] = 255;
        }
        
        processedPixels = batchEnd;
        
        if (processedPixels < totalPixels) {
          setTimeout(processBatch, 0);
        } else {
          mapCacheCtx.putImageData(imageData, 0, 0);
          mapCacheValid = true;
          const endTime = performance.now();
          console.log(`地图缓存重建完成(主线程): ${totalPixels}像素, 耗时${(endTime - startTime).toFixed(1)}ms`);
          drawMap();
        }
      }
      
      processBatch();
    }
    
    // 十六进制颜色转RGB
    function hexToRgb(hex) {
      const result = /^#?([a-f\d]{2})([a-f\d]{2})([a-f\d]{2})$/i.exec(hex);
      return result ? {
        r: parseInt(result[1], 16),
        g: parseInt(result[2], 16),
        b: parseInt(result[3], 16)
      } : { r: 0, g: 0, b: 0 };
    }
    
    // 直接从原始地图数据渲染（缩放较大时使用，以获得清晰细节）
    // 仅渲染画布可见区域，逐行扫描合并同色像素以减少 fillRect 调用
    function drawMapDirectFromData(ctx, map, scale, offsetX, offsetY, canvasW, canvasH) {
      const info = map.info;
      const data = map.data;
      const originX = info.origin.position.x;
      const originY = info.origin.position.y;
      const cellSize = info.resolution * scale; // 每个地图格子在画布上的像素大小

      // 缓存颜色字符串
      const obsColor = mapColors.obstacle;
      const posObsColor = mapColors.possibleObstacle;
      const unkColor = mapColors.unknown;
      const freeColor = mapColors.free;

      // 计算可见区域的地图格子范围
      // canvasX = offsetX + (worldX - originX) * scale
      // worldX = originX + col * resolution
      // => col = (canvasX - offsetX) / cellSize
      const startCol = Math.max(0, Math.floor((-offsetX) / cellSize));
      const endCol = Math.min(info.width, Math.ceil((canvasW - offsetX) / cellSize));
      const startRow = Math.max(0, Math.floor((offsetY - canvasH) / cellSize));
      const endRow = Math.min(info.height, Math.ceil(offsetY / cellSize));

      // 逐行扫描，合并同色连续像素
      // 注：row 递增方向 = 世界坐标Y递增方向 = 画布从下到上，
      // 而 ROS OccupancyGrid 数据 data[row * width + col] 中 row=0 = 地图底部(最小Y)，
      // 所以直接用 row 索引数据，不需要翻转。
      for (let row = startRow; row < endRow; row++) {
        const dataRowBase = row * info.width;
        // canvasY 是当前行 cell 的左上角Y坐标（fillRect 从左上角绘制）
        const wy = originY + row * info.resolution; // 当前行底部在世界坐标系的Y值
        const cy = offsetY - (wy - originY) * scale - cellSize;

        let runStartCol = startCol;
        let prevColor = null;

        for (let col = startCol; col <= endCol; col++) {
          let color;
          if (col < endCol) {
            const value = data[dataRowBase + col];
            if (value === -1) color = unkColor;
            else if (value > 50) color = obsColor;
            else if (value > 0) color = posObsColor;
            else color = freeColor;
          } else {
            color = null; // 哨兵值，触发最后一次绘制
          }

          if (color !== prevColor) {
            if (prevColor !== null && col > runStartCol) {
              const wx = originX + runStartCol * info.resolution;
              const cx = offsetX + (wx - originX) * scale;
              const runWidth = (col - runStartCol) * cellSize;
              ctx.fillStyle = prevColor;
              ctx.fillRect(cx, cy, runWidth, cellSize);
            }
            runStartCol = col;
            prevColor = color;
          }
        }
      }
    }

    // 同步绘制地图（用于性能计数）
    function drawMapSync() {
      const drawStartTime = performance.now();
      
      // 清空画布
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      
      if (!currentMap) {
        ctx.fillStyle = '#999';
        ctx.font = '16px Arial';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        
        if (mapWaitTimedOut) {
          // 超时提示
          ctx.fillStyle = '#ff4444';
          ctx.font = 'bold 18px Arial';
          ctx.fillText('[超时] 地图接收超时', canvas.width / 2, canvas.height / 2 - 60);
          ctx.font = '14px Arial';
          ctx.fillStyle = '#ff8888';
          ctx.fillText('可能原因及排查步骤：', canvas.width / 2, canvas.height / 2 - 25);
          ctx.fillStyle = '#ffaa66';
          ctx.fillText('1. rosbridge fragment_timeout(10s) 对大图传输不够，已自动重试中', canvas.width / 2, canvas.height / 2);
          ctx.fillText('2. map_server/octomap_server 生成大图耗时过长', canvas.width / 2, canvas.height / 2 + 22);
          ctx.fillText('3. 在终端执行 ros2 topic echo /map --once | wc -c 检查地图大小', canvas.width / 2, canvas.height / 2 + 44);
        } else {
          const elapsed = Math.floor((performance.now() - mapWaitStartTime) / 1000);
          ctx.fillText(`等待地图数据... (${elapsed}s)`, canvas.width / 2, canvas.height / 2);
        }
        return { cacheRebuildTime: 0 };
      }
      
      const info = currentMap.info;
      
      // 计算地图在Canvas上的绘制参数
      const mapWidthPixels = info.width * info.resolution * scale;
      const mapHeightPixels = info.height * info.resolution * scale;
      
      const startX = offsetX;
      const startY = offsetY - mapHeightPixels;
      
      // 检查缓存是否需要重建（只检查，不同步重建以避免大图卡死主线程）
      const cacheRebuildStart = performance.now();
      const needsRebuild = checkMapCacheNeedsRebuild(info);
      
      if (needsRebuild) {
        // 触发异步重建（使用 Web Worker，不阻塞主线程）
        // 注意：只更新 mapCacheCanvas 尺寸，实际数据由 Worker 异步填充
        updateMapCache();
      }
      
      const cacheRebuildTime = performance.now() - cacheRebuildStart;
      
      // 根据缓存状态决定渲染方式
      const useDirectRender = !mapCacheValid || (
        mapWidthPixels > mapCacheCanvas.width * 2.0 ||
        mapHeightPixels > mapCacheCanvas.height * 2.0
      );
      
      if (useDirectRender) {
        // 计算可见区域的地图格子数量，避免大图时主线程卡死
        const cellSize = info.resolution * scale;
        const visibleCols = Math.min(info.width, Math.ceil(canvas.width / cellSize));
        const visibleRows = Math.min(info.height, Math.ceil(canvas.height / cellSize));
        const visibleCells = visibleCols * visibleRows;
        const MAX_VISIBLE_CELLS = 200000; // 最多处理20万格
        
        if (visibleCells <= MAX_VISIBLE_CELLS) {
          // 可见格数可控，直接渲染原始数据
          drawMapDirectFromData(ctx, currentMap, scale, offsetX, offsetY, canvas.width, canvas.height);
          if (!mapCacheValid && mapWidthPixels > canvas.width) {
            console.log(`[渲染] 缓存重建中，可见格数${visibleCells}，使用直接渲染`);
          }
        } else if (mapCacheCanvas && mapCacheValid) {
          // 可见格数过多（大图缩小查看），缓存可用则用它
          console.log(`[渲染优化] 可见格数${visibleCells}超过${MAX_VISIBLE_CELLS}，使用缓存渲染（可能有轻微模糊）`);
          ctx.imageSmoothingEnabled = true;
          ctx.drawImage(mapCacheCanvas, startX, startY, mapWidthPixels, mapHeightPixels);
        } else {
          // 缓存不可用，只显示提示
          ctx.fillStyle = '#999';
          ctx.font = '16px Arial';
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillText('地图加载中...', canvas.width / 2, canvas.height / 2);
        }
      } else {
        // 缓存有效且尺寸合适，直接使用缓存
        ctx.imageSmoothingEnabled = true;
        ctx.drawImage(mapCacheCanvas, startX, startY, mapWidthPixels, mapHeightPixels);
      }
      
      // 绘制原点
      ctx.strokeStyle = '#0000ff';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(offsetX, offsetY, 5, 0, 2 * Math.PI);
      ctx.stroke();
      
      // 添加原点标签
      ctx.fillStyle = '#0000ff';
      ctx.font = '12px Arial';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'top';
      ctx.fillText('原点 (0,0)', offsetX + 8, offsetY + 8);
      
      // 绘制路径规划
      drawPlanPath();
      
      // 绘制机器人足迹
      drawRobotFootprint();
      
      // 绘制机器人位置
      updateRobotMarker();
      
      // 绘制目标位置
      updateGoalMarker();
      
      // 更新初始点标记
      updateInitialPoseMarker();
      
      const drawEndTime = performance.now();
      const drawDuration = drawEndTime - drawStartTime;
      
      if (drawDuration > 16 || cacheRebuildTime > 16) {
        console.log(`[地图渲染] 总耗时:${drawDuration.toFixed(1)}ms | 缓存重建:${cacheRebuildTime.toFixed(1)}ms`);
      }
      
      // 返回缓存重建时间，用于性能分析
      return { cacheRebuildTime: cacheRebuildTime };
    }
    
    // 检查地图缓存是否需要重建
    function checkMapCacheNeedsRebuild(info) {
      if (!currentMap) return false;
      
      const data = currentMap.data;
      
      // 计算目标缓存尺寸
      const MAX_CACHE_SIZE = 8192;
      const maxDimension = Math.max(info.width, info.height);
      let targetWidth = info.width;
      let targetHeight = info.height;
      
      if (maxDimension > MAX_CACHE_SIZE) {
        const scaleFactor = MAX_CACHE_SIZE / maxDimension;
        targetWidth = Math.round(info.width * scaleFactor);
        targetHeight = Math.round(info.height * scaleFactor);
      }
      
      // 检查Canvas是否需要重新创建
      if (!mapCacheCanvas || mapCacheCanvas.width !== targetWidth || mapCacheCanvas.height !== targetHeight) {
        mapCacheCanvas = document.createElement('canvas');
        mapCacheCanvas.width = targetWidth;
        mapCacheCanvas.height = targetHeight;
        mapCacheCtx = mapCacheCanvas.getContext('2d');
        return true;
      }
      
      // 检查缓存是否有效
      return !mapCacheValid;
    }
    
    // 同步重建地图缓存（用于性能计数）
    function rebuildMapCacheSync(info, data) {
      const startTime = performance.now();
      
      // 计算是否需要预缩放
      const MAX_CACHE_SIZE = 8192;
      const maxDimension = Math.max(info.width, info.height);
      let targetWidth = info.width;
      let targetHeight = info.height;
      let scaleFactor = 1.0;
      
      if (maxDimension > MAX_CACHE_SIZE) {
        scaleFactor = MAX_CACHE_SIZE / maxDimension;
        targetWidth = Math.round(info.width * scaleFactor);
        targetHeight = Math.round(info.height * scaleFactor);
      }
      
      const imageData = mapCacheCtx.createImageData(targetWidth, targetHeight);
      const pixels = imageData.data;
      
      // 预解析颜色
      const obstacleColor = hexToRgb(mapColors.obstacle);
      const possibleObstacleColor = hexToRgb(mapColors.possibleObstacle);
      const unknownColor = hexToRgb(mapColors.unknown);
      const freeColor = hexToRgb(mapColors.free);
      
      if (scaleFactor < 1.0) {
        // 需要预缩放 - 使用双线性插值
        for (let targetRow = 0; targetRow < targetHeight; targetRow++) {
          for (let targetCol = 0; targetCol < targetWidth; targetCol++) {
            // 计算源坐标（浮点数）
            const srcX = targetCol / scaleFactor;
            const srcY = (info.height - 1) - (targetRow / scaleFactor);
            
            // 四个邻近像素坐标（含边界保护）
            const x0_f = Math.floor(srcX);
            const y0_f = Math.floor(srcY);
            const fracX = Math.max(0, Math.min(1, srcX - x0_f));
            const fracY = Math.max(0, Math.min(1, srcY - y0_f));
            const x0 = Math.max(0, Math.min(x0_f, info.width - 1));
            const x1 = Math.max(0, Math.min(x0_f + 1, info.width - 1));
            const y0 = Math.max(0, Math.min(y0_f, info.height - 1));
            const y1 = Math.max(0, Math.min(y0_f + 1, info.height - 1));
            
            // 获取四个邻近像素的值
            const v00 = data[y0 * info.width + x0];
            const v10 = data[y0 * info.width + x1];
            const v01 = data[y1 * info.width + x0];
            const v11 = data[y1 * info.width + x1];
            
            // 计算未知权重（值为-1表示未知区域）
            const u00 = v00 === -1 ? 1 : 0;
            const u10 = v10 === -1 ? 1 : 0;
            const u01 = v01 === -1 ? 1 : 0;
            const u11 = v11 === -1 ? 1 : 0;
            
            // 双线性插值 - 未知权重
            const unkTop = u00 * (1 - fracX) + u10 * fracX;
            const unkBottom = u01 * (1 - fracX) + u11 * fracX;
            const unknownWeight = unkTop * (1 - fracY) + unkBottom * fracY;
            
            // 将-1（未知）转换为0用于占用值插值
            const n00 = v00 === -1 ? 0 : v00;
            const n10 = v10 === -1 ? 0 : v10;
            const n01 = v01 === -1 ? 0 : v01;
            const n11 = v11 === -1 ? 0 : v11;
            
            // 双线性插值 - 占用值
            const top = n00 * (1 - fracX) + n10 * fracX;
            const bottom = n01 * (1 - fracX) + n11 * fracX;
            const interpolatedValue = top * (1 - fracY) + bottom * fracY;
            
            const pixelIndex = (targetRow * targetWidth + targetCol) * 4;
            
            let color;
            // 如果超过半数为未知区域，则标记为未知
            if (unknownWeight > 0.5) {
              color = unknownColor;
            } else {
              const value = Math.round(interpolatedValue);
              if (value > 50) {
                color = obstacleColor;
              } else if (value > 0) {
                color = possibleObstacleColor;
              } else {
                color = freeColor;
              }
            }
            
            pixels[pixelIndex] = color.r;
            pixels[pixelIndex + 1] = color.g;
            pixels[pixelIndex + 2] = color.b;
            pixels[pixelIndex + 3] = 255;
          }
        }
      } else {
        // 不需要预缩放
        for (let row = 0; row < info.height; row++) {
          const flippedRow = info.height - 1 - row;
          
          for (let col = 0; col < info.width; col++) {
            const dataIndex = flippedRow * info.width + col;
            const value = data[dataIndex];
            
            const pixelIndex = (row * info.width + col) * 4;
            
            let color;
            if (value === -1) {
              color = unknownColor;
            } else if (value > 50) {
              color = obstacleColor;
            } else if (value > 0) {
              color = possibleObstacleColor;
            } else {
              color = freeColor;
            }
            
            pixels[pixelIndex] = color.r;
            pixels[pixelIndex + 1] = color.g;
            pixels[pixelIndex + 2] = color.b;
            pixels[pixelIndex + 3] = 255;
          }
        }
      }
      
      mapCacheCtx.putImageData(imageData, 0, 0);
      mapCacheValid = true;
      
      // 保存缩放信息
      window.mapCacheScaleFactor = scaleFactor;
      window.mapCacheOriginalWidth = info.width;
      window.mapCacheOriginalHeight = info.height;
      window.mapCacheWidth = targetWidth;
      window.mapCacheHeight = targetHeight;
      
      const endTime = performance.now();
      console.log(`[缓存重建-同步] ${info.width}x${info.height} -> ${targetWidth}x${targetHeight}像素, 耗时:${(endTime - startTime).toFixed(1)}ms`);
    }
    
    // 优化的地图绘制函数 - 只绘制地图，不绘制激光（异步版本，用于动画帧）
    function drawMap() {
      // 标记地图渲染待处理
      mapRenderPending = true;
      
      // 使用 requestAnimationFrame 在下一帧渲染
      requestAnimationFrame(() => {
        if (!mapRenderPending) return;
        mapRenderPending = false;
        drawMapSync();
      });
    }
    
    // 独立的激光扫描渲染循环 - 高频率更新
    function startLaserRenderLoop() {
      function renderLoop() {
        // 每次渲染前确保激光Canvas不会拦截鼠标事件
        laserCanvas.style.pointerEvents = 'none';
        
        if (laserRenderPending) {
          laserRenderPending = false;
          // 清空激光Canvas
          laserCtx.clearRect(0, 0, laserCanvas.width, laserCanvas.height);
          // 先绘制 costmap，再绘制激光（激光在最上层）
          if (lastLocalCostmap && currentMap && showLocalCostmap) {
            drawLocalCostmapOnly();
          }
          if (lastLaserScanData && currentMap && showLaserScan) {
            drawLaserScanOnly();
          }
        }
        requestAnimationFrame(renderLoop);
      }
      requestAnimationFrame(renderLoop);
    }
    
    // 只绘制激光扫描数据（使用独立的Canvas，不重新绘制地图）
    function drawLaserScanOnly() {
      if (!lastLaserScanData || !currentMap || !showLaserScan) {
        return;
      }
      
      const startTime = performance.now();
      
      // 绘制激光点
      const ranges = lastLaserScanData.ranges;
      const angleMin = lastLaserScanData.angle_min;
      const angleIncrement = lastLaserScanData.angle_increment;
      const originX = currentMap.info.origin.position.x;
      const originY = currentMap.info.origin.position.y;
      
      laserCtx.fillStyle = '#ff0000';
      
      for (let i = 0; i < ranges.length; i++) {
        const range = ranges[i];
        if (range < lastLaserScanData.range_min || range > lastLaserScanData.range_max) {
          continue;
        }
        
        const angle = angleMin + i * angleIncrement + robotPosition.theta;
        const x = robotPosition.x + range * Math.cos(angle);
        const y = robotPosition.y + range * Math.sin(angle);
        
        const canvasX = offsetX + (x - originX) * scale;
        const canvasY = offsetY - (y - originY) * scale;
        
        laserCtx.beginPath();
        laserCtx.arc(canvasX, canvasY, 2, 0, 2 * Math.PI);
        laserCtx.fill();
      }
      
      const duration = performance.now() - startTime;
      if (duration > 8) {
        console.log(`[激光渲染] 耗时: ${duration.toFixed(2)}ms`);
      }
    }
    
    // 绘制 local_costmap（使用独立Canvas，costmap颜色方案）
    function drawLocalCostmapOnly() {
      if (!lastLocalCostmap || !currentMap) {
        return;
      }
      
      const startTime = performance.now();
      const cm = lastLocalCostmap;
      const data = cm.data;
      const width = cm.info.width;
      const height = cm.info.height;
      const resolution = cm.info.resolution;
      const originX = cm.info.origin.position.x;
      const originY = cm.info.origin.position.y;
      const mapOriginX = currentMap.info.origin.position.x;
      const mapOriginY = currentMap.info.origin.position.y;
      const cellSize = resolution * scale;
      
      if (!data) return;
      
      // 按 costmap 颜色方案逐格绘制（半透明填充，激光点叠加在上层）
      for (let cy = 0; cy < height; cy++) {
        const worldY = originY + cy * resolution;
        for (let cx = 0; cx < width; cx++) {
          const value = data[cy * width + cx];
          if (value === 0 || value === 255) continue; // free or unknown, skip
          
          const worldX = originX + cx * resolution;
          const canvasX = offsetX + (worldX - mapOriginX) * scale;
          const canvasY = offsetY - (worldY - mapOriginY) * scale - cellSize; // fillRect从左上角绘制
          
          if (canvasX + cellSize < 0 || canvasX >= laserCanvas.width ||
              canvasY + cellSize < 0 || canvasY >= laserCanvas.height) continue;
          
          if (value >= 100) {
            laserCtx.fillStyle = 'rgba(128, 0, 0, 0.78)';    // lethal: dark red
          } else if (value >= 75) {
            laserCtx.fillStyle = 'rgba(255, 0, 0, 0.47)';    // high cost: red
          } else if (value >= 50) {
            laserCtx.fillStyle = 'rgba(255, 140, 0, 0.47)';  // medium-high: orange
          } else if (value >= 25) {
            laserCtx.fillStyle = 'rgba(255, 255, 0, 0.39)';  // medium: yellow
          } else {
            laserCtx.fillStyle = 'rgba(0, 255, 255, 0.31)';  // low cost: cyan
          }
          
          laserCtx.fillRect(canvasX, canvasY, Math.max(cellSize, 1), Math.max(cellSize, 1));
        }
      }
      
      const duration = performance.now() - startTime;
      if (duration > 16) {
        console.log(`[costmap渲染] 耗时: ${duration.toFixed(2)}ms, 尺寸:${width}x${height}`);
      }
    }
    
    // 更新机器人标记位置
     function updateRobotMarker() {
       const marker = document.getElementById('robot-marker');
       
       if (currentMap) {
         // 转换世界坐标到Canvas坐标
         // 考虑地图origin偏移
         const originX = currentMap.info.origin.position.x;
         const originY = currentMap.info.origin.position.y;
         
         // Y坐标计算从原点（左下角）向上延伸
         const canvasX = offsetX + (robotPosition.x - originX) * scale;
         const canvasY = offsetY - (robotPosition.y - originY) * scale;
         
         // 设置标记位置
         marker.style.left = canvasX + 'px';
         marker.style.top = canvasY + 'px';
         marker.style.transform = 'translate(-50%, -50%)'; // 不旋转div，在SVG内部旋转
         marker.style.display = 'block';
         
         // 清除之前的SVG
         const existingSvg = marker.querySelector('svg');
         if (existingSvg) {
           existingSvg.remove();
         }
         
         // 创建SVG箭头
         const svgNS = 'http://www.w3.org/2000/svg';
         const svg = document.createElementNS(svgNS, 'svg');
         svg.setAttribute('width', '30');
         svg.setAttribute('height', '30');
         svg.setAttribute('viewBox', '0 0 30 30');
         
         // 创建三角形路径（尖角朝向右侧，即x轴正方向）
         // 只有3个顶点：尖角在 (25, 15)，底边左端在 (2, 5)，底边右端在 (2, 25)
         const path = document.createElementNS(svgNS, 'path');
         path.setAttribute('d', 'M 25 15 L 2 5 L 2 25 Z'); // 尖角朝右的等腰三角形
         path.setAttribute('fill', '#ff0000');
         path.setAttribute('stroke', '#cc0000');
         path.setAttribute('stroke-width', '1');
         
         // 在SVG内部旋转三角形（SVG y轴向下，地图y轴向上，需要取反）
         const rotationAngle = -robotPosition.theta * (180 / Math.PI);
         path.setAttribute('transform', `rotate(${rotationAngle} 15 15)`);
         
         svg.appendChild(path);
         marker.appendChild(svg);
       } else {
         marker.style.display = 'none';
       }
     }
     
     // 更新目标标记位置
     function updateGoalMarker() {
       const marker = document.getElementById('goal-marker');
       
       if (goalPosition && currentMap) {
         // 转换世界坐标到Canvas坐标
         // 考虑地图origin偏移
         const originX = currentMap.info.origin.position.x;
         const originY = currentMap.info.origin.position.y;
         
         // Y坐标计算从原点（左下角）向上延伸
         const canvasX = offsetX + (goalPosition.x - originX) * scale;
         const canvasY = offsetY - (goalPosition.y - originY) * scale;
         
         // 设置标记位置
         marker.style.left = canvasX + 'px';
         marker.style.top = canvasY + 'px';
         marker.style.display = 'block';
         
         // 如果有朝向信息，显示箭头
         if (goalPosition.theta !== undefined) {
           // 清除之前的箭头
           const existingArrow = document.getElementById('goal-arrow');
           if (existingArrow) {
             existingArrow.remove();
           }
           
           // 使用SVG创建细长的等腰三角形箭头
           const arrow = document.createElement('div');
           arrow.id = 'goal-arrow';
           arrow.style.position = 'absolute';
           arrow.style.width = '30px';
           arrow.style.height = '30px';
           arrow.style.zIndex = '1';
           arrow.style.left = canvasX + 'px';
           arrow.style.top = canvasY + 'px';
           arrow.style.transform = 'translate(-50%, -50%)'; // 不旋转div，在SVG内部旋转
           
           // 创建SVG箭头
           const svgNS = 'http://www.w3.org/2000/svg';
           const svg = document.createElementNS(svgNS, 'svg');
           svg.setAttribute('width', '30');
           svg.setAttribute('height', '30');
           svg.setAttribute('viewBox', '0 0 30 30');
           
           // 创建三角形路径（尖角朝向右侧，即x轴正方向）
           // 只有3个顶点：尖角在 (25, 15)，底边左端在 (2, 5)，底边右端在 (2, 25)
           const path = document.createElementNS(svgNS, 'path');
           path.setAttribute('d', 'M 25 15 L 2 5 L 2 25 Z'); // 尖角朝右的等腰三角形
           path.setAttribute('fill', '#00ff00');
           path.setAttribute('stroke', '#008800');
           path.setAttribute('stroke-width', '1');
           
           // 在SVG内部旋转三角形（SVG y轴向下，地图y轴向上，需要取反）
           const rotationAngle = -goalPosition.theta * (180 / Math.PI);
           path.setAttribute('transform', `rotate(${rotationAngle} 15 15)`);
           
           svg.appendChild(path);
           arrow.appendChild(svg);
           
           document.getElementById('map-container').appendChild(arrow);
         }
       } else {
         marker.style.display = 'none';
         // 清除箭头
         const existingArrow = document.getElementById('goal-arrow');
         if (existingArrow) {
           existingArrow.remove();
         }
       }
     }
    
    // === 连接 ROS ===
    function connectROS() {
      // 确保主机名有效
      const hostname = ROSBRIDGE_SERVER_IP || location.hostname || 'localhost';
      const wsUrl = "ws://" + hostname + ":" + ROSBRIDGE_SERVER_PORT;
      
      console.log('正在连接到ROS Bridge:', wsUrl);
      
      ros = new ROSLIB.Ros({
        url: wsUrl
      });

      ros.on("connection", function () {
        document.getElementById("conn-status").innerHTML = "✅ 已连接";
        document.getElementById("conn-status").style.color = "#00ff7f";
        console.log('已连接到ROS Bridge服务器');
        console.log('WebSocket URL:', wsUrl);
        
        // 启动map->odom TF查询定时器
        startMapToOdomTFQuery(ros);
        
        // 检查 /slam_toolbox/feedback 话题是否存在
        checkAndSwitchPositionSource(ros);
      });

      ros.on("error", function (error) {
        document.getElementById("conn-status").innerHTML = "❌ 连接错误";
        document.getElementById("conn-status").style.color = "red";
        console.error('ROS Bridge连接错误:', error);
      });

      ros.on("close", function () {
        document.getElementById("conn-status").innerHTML = "⚠️ 已断开";
        document.getElementById("conn-status").style.color = "orange";
        console.log('ROS Bridge连接已关闭');
      });
      
      // 订阅地图主题（保存引用以便重试）
      var mapTopic = new ROSLIB.Topic({
        ros: ros,
        name: MAP_TOPIC,
        messageType: 'nav_msgs/OccupancyGrid',
        qos: {durability: 'transient_local', reliability: 'reliable'}
      });
      
      console.log('正在订阅地图话题:', MAP_TOPIC);
      
      // 记录上一次地图尺寸，避免不必要的重新计算
      let lastMapWidth = 0;
      let lastMapHeight = 0;
      let lastMapReceiveTime = 0;
      let lastMapProcessCompleteTime = 0; // 上一次处理完成的时间
      let mapUpdateCount = 0;
      
      // 地图重试订阅相关
      let mapRetryCount = 0;
      const MAP_MAX_RETRIES = 3;
      
      // 启动地图接收超时检测
      function startMapTimeoutCheck() {
        mapWaitStartTime = performance.now();
        mapWaitTimedOut = false;
        setTimeout(function checkMapTimeout() {
          if (!currentMap && mapWaitStartTime > 0) {
            mapRetryCount++;
            if (mapRetryCount <= MAP_MAX_RETRIES) {
              mapWaitTimedOut = true;
              console.warn(`[地图超时] 第${mapRetryCount}次超时，正在重新订阅地图话题...`);
              // 退避重试：指数退避 2s, 4s, 8s
              const backoffMs = Math.min(2000 * Math.pow(2, mapRetryCount - 1), 10000);
              document.getElementById('map-info').innerHTML = `⏳ 地图接收超时(第${mapRetryCount}次)，${backoffMs/1000}s后重试... 地图尺寸可能过大`;
              // 取消旧订阅，重新订阅
              mapTopic.unsubscribe();
              setTimeout(() => {
                mapWaitStartTime = performance.now();
                mapWaitTimedOut = false;
                mapTopic.subscribe(mapCallback);
                console.log(`[地图重试] 已重新订阅 ${MAP_TOPIC}，重试次数:${mapRetryCount}`);
                // 重新启动超时检测
                setTimeout(checkMapTimeout, MAP_WAIT_TIMEOUT_MS);
              }, backoffMs);
            } else {
              mapWaitTimedOut = true;
              console.error(`[地图超时] 已重试${MAP_MAX_RETRIES}次仍未收到地图数据`);
            }
          }
        }, MAP_WAIT_TIMEOUT_MS);
      }
      
      // 地图消息回调（命名以便重用时引用）
      function mapCallback(mapMsg) {
        mapRetryCount = 0; // 收到数据后重置重试计数
        const receiveTime = performance.now();
        mapUpdateCount++;
        
        // 如果正在处理地图数据，丢弃当前数据，只保存最新的待处理数据
        if (isProcessingMap) {
          pendingMapData = mapMsg;
          pendingMapReceiveTime = receiveTime;
          if (mapUpdateCount % 10 === 0) {
            console.log(`[地图队列] 正在处理中，丢弃当前数据，保存为待处理`);
          }
          return;
        }
        
        // 开始处理地图数据
        processMapData(mapMsg, receiveTime);
      }
      
      // 首次订阅地图并启动超时检测
      mapTopic.subscribe(mapCallback);
      startMapTimeoutCheck();
      
      // 处理地图数据的函数
      function processMapData(mapMsg, originalReceiveTime) {
        // 收到地图数据，清除超时状态
        mapWaitTimedOut = false;
        mapWaitStartTime = 0;
        
        isProcessingMap = true;
        pendingMapData = null;
        
        const receiveTime = originalReceiveTime || performance.now();
        
        // 计算时间间隔（只在真正处理时计算和更新）
        const timeSinceLastMap = receiveTime - lastMapReceiveTime;
        const timeSinceLastProcess = lastMapProcessCompleteTime > 0 ? receiveTime - lastMapProcessCompleteTime : 0;
        lastMapReceiveTime = receiveTime;
        
        // 每10次更新打印一次统计信息
        if (mapUpdateCount % 10 === 0) {
          console.log(`[地图更新统计] 第${mapUpdateCount}次更新，距上次接收${timeSinceLastMap.toFixed(0)}ms，距上次处理完成${timeSinceLastProcess.toFixed(0)}ms，地图尺寸:${mapMsg.info.width}x${mapMsg.info.height}，数据大小:${mapMsg.data ? mapMsg.data.length : 0}字节`);
        }
        
        const processStartTime = performance.now();
        
        // 计算等待时间（从接收到开始处理的时间差）
        const waitTime = processStartTime - receiveTime;
        
        const step1Time = performance.now();
        
        try {
          // 更新地图信息显示
          document.getElementById('map-info').innerHTML = `地图信息：${mapMsg.info.width}x${mapMsg.info.height}，分辨率：${mapMsg.info.resolution}m`;
          
          // 检查地图尺寸是否变化
          const mapSizeChanged = (lastMapWidth !== mapMsg.info.width || lastMapHeight !== mapMsg.info.height);
          
          // 保存地图数据
          currentMap = mapMsg;
          
          const step2Time = performance.now();
          
          // 只在地图尺寸变化时重新计算缩放和偏移
          if (mapSizeChanged) {
            console.log('地图尺寸变化:', lastMapWidth, 'x', lastMapHeight, '->', mapMsg.info.width, 'x', mapMsg.info.height);
            lastMapWidth = mapMsg.info.width;
            lastMapHeight = mapMsg.info.height;
            
            // 初次加载地图时自适应全图并居中，之后保留当前缩放级别
            const newOriginX = mapMsg.info.origin.position.x;
            const newOriginY = mapMsg.info.origin.position.y;
            if (!window._initialMapLoaded) {
              window._initialMapLoaded = true;
              const mapWidthMeters = mapMsg.info.width * mapMsg.info.resolution;
              const mapHeightMeters = mapMsg.info.height * mapMsg.info.resolution;
              const fitScaleX = canvas.width / mapWidthMeters * 0.95;
              const fitScaleY = canvas.height / mapHeightMeters * 0.95;
              scale = Math.min(fitScaleX, fitScaleY);
            }
            // 首次加载地图时居中显示地图中心，否则基于机器人位置居中
            if (window._initialMapLoaded && !window._mapCentered) {
              window._mapCentered = true;
              const mapCenterX = newOriginX + (mapMsg.info.width * mapMsg.info.resolution) / 2;
              const mapCenterY = newOriginY + (mapMsg.info.height * mapMsg.info.resolution) / 2;
              offsetX = (canvas.width / 2) - (mapCenterX - newOriginX) * scale;
              offsetY = (canvas.height / 2) + (mapCenterY - newOriginY) * scale;
            } else {
              offsetX = (canvas.width / 2) - (robotPosition.x - newOriginX) * scale;
              offsetY = (canvas.height / 2) + (robotPosition.y - newOriginY) * scale;
            }
            
            // 防抖：地图尺寸变化后，延迟500ms再重建缓存
            // 避免建图过程中频繁重建缓存导致卡顿
            clearTimeout(cacheRebuildTimeout);
            cacheRebuildTimeout = setTimeout(() => {
              console.log('地图尺寸稳定，重建缓存');
              mapCacheValid = false;
              // 触发一次重绘以使用新缓存
              drawMap();
            }, 500);
          }
          
          const step3Time = performance.now();
          
          // 绘制地图（同步执行，不等待requestAnimationFrame）
          const drawResult = drawMapSync();
          
          const processTime = performance.now();
          
          // 详细性能分析（每10次或耗时超过100ms时打印）
          const totalTime = processTime - lastMapProcessCompleteTime;
          const step1Time_ms = step1Time - processStartTime;
          const step2Time_ms = step2Time - step1Time;
          const step3Time_ms = step3Time - step2Time;
          const drawTime_ms = processTime - step3Time;
          const cacheRebuildTime_ms = drawResult && drawResult.cacheRebuildTime ? drawResult.cacheRebuildTime : 0;
          
          if (mapUpdateCount % 10 === 0 || totalTime > 100) {
            const rosIntervalTime = timeSinceLastProcess - waitTime - step1Time_ms - step2Time_ms - step3Time_ms - drawTime_ms;
            if (cacheRebuildTime_ms > 0) {
              console.log(`[性能分析] 总耗时:${totalTime.toFixed(1)}ms | ROS间隔:${rosIntervalTime.toFixed(1)}ms | 等待:${waitTime.toFixed(1)}ms | 接收:${step1Time_ms.toFixed(1)}ms | 数据处理:${step2Time_ms.toFixed(1)}ms | 缩放计算:${step3Time_ms.toFixed(1)}ms | 绘制:${drawTime_ms.toFixed(1)}ms (含缓存重建:${cacheRebuildTime_ms.toFixed(1)}ms)`);
            } else {
              console.log(`[性能分析] 总耗时:${totalTime.toFixed(1)}ms | ROS间隔:${rosIntervalTime.toFixed(1)}ms | 等待:${waitTime.toFixed(1)}ms | 接收:${step1Time_ms.toFixed(1)}ms | 数据处理:${step2Time_ms.toFixed(1)}ms | 缩放计算:${step3Time_ms.toFixed(1)}ms | 绘制:${drawTime_ms.toFixed(1)}ms`);
            }
          }
        } catch (error) {
          console.error('处理地图数据时出错:', error);
          document.getElementById('map-info').innerHTML = `地图信息：处理失败 - ${error.message}`;
        } finally {
          // 处理完成，记录完成时间
          isProcessingMap = false;
          lastMapProcessCompleteTime = performance.now();
          
          // 如果有待处理的数据，处理最新的那个
          if (pendingMapData) {
            console.log(`[地图队列] 处理完成，继续处理待处理的最新数据`);
            const pendingData = pendingMapData;
            const pendingTime = pendingMapReceiveTime;
            pendingMapData = null;
            pendingMapReceiveTime = 0;
            processMapData(pendingData, pendingTime);
          }
        }
      }
      
      // 四元数转欧拉角（yaw）的函数
      function quaternionToYaw(orientation) {
        // 使用四元数到欧拉角的转换公式计算yaw
        const x = orientation.x;
        const y = orientation.y;
        const z = orientation.z;
        const w = orientation.w;
        
        // 计算yaw (绕Z轴旋转)
        const siny_cosp = 2 * (w * z + x * y);
        const cosy_cosp = 1 - 2 * (y * y + z * z);
        const yaw = Math.atan2(siny_cosp, cosy_cosp);
        
        return yaw;
      }

      function quaternionFromYaw(yaw) {
        return { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
      }
      
      // 启动TF查询，跟踪全部帧链：map→odom→world→base_footprint
      function startMapToOdomTFQuery(ros) {
        console.log('启动TF查询，跟踪map→odom→world→base_footprint链');
        
        // 处理TF消息的通用函数（同时用于/tf和/tf_static）
        function processTfMessage(tfMsg) {
          if (!tfMsg.transforms) return;
          
          // 先遍历，提取map→odom和odom→world
          for (let t of tfMsg.transforms) {
            const parent = t.header.frame_id;
            const child = t.child_frame_id;
            
            // map→odom
            if (parent === nsFrame('map') && child === nsFrame('odom')) {
              mapToOdomTransform = extractTransform(t.transform);
              lastMapToOdomUpdate = Date.now();
              console.log('[TF-DEBUG] 收到map→odom变换:', 
                'tx=', mapToOdomTransform.translation.x.toFixed(3), 
                'ty=', mapToOdomTransform.translation.y.toFixed(3),
                'from topic:', tfMsg._topic || 'unknown');
            }
            
            // odom→world
            if (parent === nsFrame('odom') && child === nsFrame('world')) {
              window.odomToWorldTransform = extractTransform(t.transform);
            }

            // map→world（如果直连，兼容旧逻辑）
            if (parent === nsFrame('map') && child === nsFrame('world')) {
              window.mapToWorldTransform = extractTransform(t.transform);
            }
          }
          
          // 从map→odom + odom→world 合成 map→world
          if (mapToOdomTransform && window.odomToWorldTransform) {
            window.mapToWorldTransform = composeTransforms(mapToOdomTransform, window.odomToWorldTransform);
          } else if (mapToOdomTransform && !window.odomToWorldTransform) {
            // odom→world未发布（恒等变换），直接用map→odom作为map→world
            window.mapToWorldTransform = mapToOdomTransform;
          }
          
          // 再遍历，从world→base_footprint推算机器人位置
          for (let t of tfMsg.transforms) {
            if (t.child_frame_id === nsFrame('base_footprint')) {
              const parent = t.header.frame_id;
              const wp = extractTransform(t.transform);
              
              let pos = null;
              let method = '';
              if (parent === nsFrame('world')) {
                method = 'applyMapToWorldTransform(world→base)';
                pos = applyMapToWorldTransform(wp.translation.x, wp.translation.y, quaternionToYaw(wp.rotation));
              } else if (parent === nsFrame('odom') && mapToOdomTransform) {
                method = 'applyMapToOdomTransform(odom→base)';
                pos = applyMapToOdomTransform(wp.translation.x, wp.translation.y, quaternionToYaw(wp.rotation));
              }
              
              if (pos) {
                if (window.mapToWorldTransform) {
                  console.log('[TF-DEBUG] 机器人位置计算:', method,
                    ' | world base:', wp.translation.x.toFixed(3), wp.translation.y.toFixed(3),
                    ' | map→world:', window.mapToWorldTransform.translation.x.toFixed(3), window.mapToWorldTransform.translation.y.toFixed(3),
                    ' |最终map位置:', pos.x.toFixed(3), pos.y.toFixed(3));
                }
                robotPosition.x = pos.x;
                robotPosition.y = pos.y;
                robotPosition.theta = pos.theta;
                drawMap();
              }
              break; // 只需要最新的一个
            }
          }
        }
        
        // 订阅 /tf（动态变换）
        const tfTopic = new ROSLIB.Topic({
          ros: ros,
          name: '/tf',
          messageType: 'tf2_msgs/TFMessage'
        });
        tfTopic.subscribe(processTfMessage);
        
        // 也订阅 /tf_static（静态变换，如map→odom）
        const tfStaticTopic = new ROSLIB.Topic({
          ros: ros,
          name: '/tf_static',
          messageType: 'tf2_msgs/TFMessage'
        });
        tfStaticTopic.subscribe(processTfMessage);
      }
      
      function extractTransform(tf) {
        return {
          translation: { x: tf.translation.x, y: tf.translation.y, z: tf.translation.z },
          rotation:    { x: tf.rotation.x, y: tf.rotation.y, z: tf.rotation.z, w: tf.rotation.w },
          timestamp: Date.now()
        };
      }
      
      function composeTransforms(a, b) {
        // 复合变换：a * b（a后施加b）
        const aYaw = quaternionToYaw(a.rotation);
        const bYaw = quaternionToYaw(b.rotation);
        const cosA = Math.cos(aYaw), sinA = Math.sin(aYaw);
        return {
          translation: {
            x: a.translation.x + b.translation.x * cosA - b.translation.y * sinA,
            y: a.translation.y + b.translation.x * sinA + b.translation.y * cosA,
            z: a.translation.z + b.translation.z
          },
          rotation: quaternionFromYaw(aYaw + bYaw),
          timestamp: Date.now()
        };
      }
      
      // 应用map->odom变换到odom坐标
      function applyMapToOdomTransform(odomX, odomY, odomTheta) {
        if (!mapToOdomTransform) {
          console.warn('map->odom变换未初始化，返回原始odom坐标');
          return { x: odomX, y: odomY, theta: odomTheta };
        }
        
        const tx = mapToOdomTransform.translation.x;
        const ty = mapToOdomTransform.translation.y;
        const mapToOdomYaw = quaternionToYaw(mapToOdomTransform.rotation);
        
        const cosYaw = Math.cos(mapToOdomYaw);
        const sinYaw = Math.sin(mapToOdomYaw);
        
        return {
          x: tx + odomX * cosYaw - odomY * sinYaw,
          y: ty + odomX * sinYaw + odomY * cosYaw,
          theta: odomTheta + mapToOdomYaw
        };
      }
      
      function applyMapToWorldTransform(worldX, worldY, worldTheta) {
        const tf = window.mapToWorldTransform;
        if (!tf) {
          console.warn('map->world变换未初始化（可能world == map），直接使用world坐标作为map坐标');
          return { x: worldX, y: worldY, theta: worldTheta };
        }

        const tx = tf.translation.x;
        const ty = tf.translation.y;
        const tfYaw = quaternionToYaw(tf.rotation);

        const cosYaw = Math.cos(tfYaw);
        const sinYaw = Math.sin(tfYaw);

        const mapX = tx + worldX * cosYaw - worldY * sinYaw;
        const mapY = ty + worldX * sinYaw + worldY * cosYaw;
        const mapTheta = worldTheta + tfYaw;

        return { x: mapX, y: mapY, theta: mapTheta };
      }

      // 不使用里程计话题，机器人位置完全从TF树中的world→base_footprint获取
      
      // 订阅AMCL位置主题
      var amclPoseTopic = new ROSLIB.Topic({
        ros: ros,
        name: AMCL_POSE_TOPIC,
        messageType: 'geometry_msgs/PoseWithCovarianceStamped'
      });
      
      amclPoseTopic.subscribe(function(poseMsg) {
        // 只有当位置源设置为amcl时才使用这些数据
        if (positionSource === 'amcl') {
          // 更新机器人位置和朝向
          robotPosition.x = poseMsg.pose.pose.position.x;
          // 注意：这里保持原始Y坐标，因为在updateRobotMarker中已经处理了翻转
          robotPosition.y = poseMsg.pose.pose.position.y;
          // 提取朝向信息
          robotPosition.theta = quaternionToYaw(poseMsg.pose.pose.orientation);
          
          // 重绘地图以更新机器人位置
          drawMap();
        }
      });
      
      // 订阅3D定位(PCL)位置主题
      var pclPoseTopic = new ROSLIB.Topic({
        ros: ros,
        name: PCL_POSE_TOPIC,
        messageType: 'geometry_msgs/PoseWithCovarianceStamped'
      });
      
      pclPoseTopic.subscribe(function(poseMsg) {
        // 只有当位置源设置为pcl_pose时才使用这些数据
        if (positionSource === 'pcl_pose') {
          robotPosition.x = poseMsg.pose.pose.position.x;
          robotPosition.y = poseMsg.pose.pose.position.y;
          robotPosition.theta = quaternionToYaw(poseMsg.pose.pose.orientation);
          drawMap();
        }
      });
      
      // 订阅激光扫描话题（根据显示开关决定是否订阅，默认订阅）
      var scanTopic = new ROSLIB.Topic({
        ros: ros,
        name: SCAN_TOPIC,
        messageType: 'sensor_msgs/LaserScan'
      });
      scanTopicObj = scanTopic;

      // 始终注册回调，再根据初始显示开关决定是否启动订阅（默认为开）
      scanTopic.subscribe(function(scanMsg) {
        try {
          lastLaserScanData = {
            angle_min: scanMsg.angle_min,
            angle_max: scanMsg.angle_max,
            angle_increment: scanMsg.angle_increment,
            range_min: scanMsg.range_min,
            range_max: scanMsg.range_max,
            ranges: scanMsg.ranges,
            intensities: scanMsg.intensities
          };
          laserScanData = lastLaserScanData;
          laserRenderPending = true;
        } catch (error) {
          console.error('处理激光扫描数据时出错:', error);
        }
      });
      if (!showLaserScan) {
        scanTopic.unsubscribe();
      }
      
      // 订阅路径规划话题
      var planTopic = new ROSLIB.Topic({
        ros: ros,
        name: PLAN_TOPIC,
        messageType: 'nav_msgs/Path'
      });
      
      console.log('正在订阅路径规划话题:', PLAN_TOPIC);
      
      planTopic.subscribe(function(planMsg) {
        try {
          // 保存路径数据
          lastPlanPath = planMsg.poses;
          
          // 触发地图重绘以显示路径
          drawMap();
        } catch (error) {
          console.error('处理路径规划数据时出错:', error);
        }
      });
      
      // 订阅机器人足迹话题
      var footprintTopic = new ROSLIB.Topic({
        ros: ros,
        name: FOOTPRINT_TOPIC,
        messageType: 'geometry_msgs/PolygonStamped'
      });
      
      console.log('正在订阅机器人足迹话题:', FOOTPRINT_TOPIC);
      
      footprintTopic.subscribe(function(footprintMsg) {
        try {
          // 保存足迹数据
          lastFootprint = footprintMsg.polygon.points;
          
          // 触发地图重绘以显示足迹
          drawMap();
        } catch (error) {
          console.error('处理机器人足迹数据时出错:', error);
        }
      });
      
      // 启动独立的激光渲染循环
      startLaserRenderLoop();

      // 订阅 local_costmap 话题（仅在显示时才实际订阅）
      var localCostmapTopic = new ROSLIB.Topic({
        ros: ros,
        name: LOCAL_COSTMAP_TOPIC,
        messageType: 'nav_msgs/OccupancyGrid'
      });
      costmapTopicObj = localCostmapTopic;

      // 始终注册回调，再根据初始显示开关决定是否启动订阅
      localCostmapTopic.subscribe(function(costmapMsg) {
        try {
          lastLocalCostmap = costmapMsg;
          if (showLocalCostmap) {
            laserRenderPending = true;
          }
        } catch (error) {
          console.error('处理 local_costmap 数据时出错:', error);
        }
      });
      if (!showLocalCostmap) {
        localCostmapTopic.unsubscribe();
      }
      
      return ros;
    }
    
    // 发布初始点
    function publishInitialPose(x, y, theta = 0) {
      if (!window.ros || !currentMap) {
        showMessage('请先确保ROS连接正常且已收到地图数据');
        return;
      }
      
      // 保存初始点位置用于显示
      initialPosePosition = { x: x, y: y, theta: theta };
      console.log('设置初始点位置:', initialPosePosition);
      
      // 创建初始点发布器（如果还没有）
      if (!window.initialPosePublisher) {
        window.initialPosePublisher = new ROSLIB.Topic({
          ros: window.ros,
          name: INITIAL_POSE_TOPIC,
          messageType: "geometry_msgs/PoseWithCovarianceStamped"
        });
      }
      
      // 创建初始点消息
      const now = Date.now() / 1000.0;
      var initialPose = new ROSLIB.Message({
        header: {
          stamp: { 
            sec: Math.floor(now), 
            nanosec: Math.floor((now % 1) * 1e9)
          },
          frame_id: nsFrame('map')
        },
        pose: {
          pose: {
            position: { x: x, y: y, z: 0 },
            orientation: { 
              x: 0, 
              y: 0, 
              z: Math.sin(theta/2), 
              w: Math.cos(theta/2) 
            }
          },
          covariance: [
            0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.06853892326654787
          ]
        }
      });
      
      // 发布初始点
      window.initialPosePublisher.publish(initialPose);
      console.log('发布初始点到话题', INITIAL_POSE_TOPIC, ':', initialPose);
      
      // 更新初始点标记
      updateInitialPoseMarker();
      
      // 更新状态显示
      document.getElementById('initial-pose-status').textContent = `已设置 (${x.toFixed(2)}, ${y.toFixed(2)})`;
      
      // 退出初始点设置模式
      window.settingInitialPose = false;
      
      showMessage(`初始点已设置：(${x.toFixed(2)}, ${y.toFixed(2)})`);
    }

    // 设置初始点模式
    function setInitialPose() {
      if (!window.ros || !currentMap) {
        showMessage('请先确保ROS连接正常且已收到地图数据');
        return;
      }
      
      window.settingInitialPose = true;
      canvas.style.cursor = 'crosshair';
      showMessage('请在地图上点击第一点定位置，第二点定方向');
      
      // 更新按钮状态
      const button = event.target;
      button.textContent = '取消设置';
      button.onclick = cancelSetInitialPose;
    }
    
    // 取消设置初始点
    function cancelSetInitialPose() {
      window.settingInitialPose = false;
      canvas.style.cursor = 'default';
      isWaitingForSecondClick = false;
      firstClickPosition = null;
      firstClickWorldPosition = null;
      removeTempMarker();
      showMessage('已取消初始点设置');
      
      // 恢复按钮状态
      const button = event.target;
      button.textContent = '设置初始点';
      button.onclick = setInitialPose;
    }
    
    // 显示消息函数
    function showMessage(message) {
      // 创建消息显示元素
      const messageElement = document.createElement('div');
      messageElement.textContent = message;
      messageElement.style.position = 'fixed';
      messageElement.style.top = '20px';
      messageElement.style.left = '50%';
      messageElement.style.transform = 'translateX(-50%)';
      messageElement.style.backgroundColor = 'rgba(0, 0, 0, 0.8)';
      messageElement.style.color = 'white';
      messageElement.style.padding = '10px 20px';
      messageElement.style.borderRadius = '5px';
      messageElement.style.zIndex = '1000';
      messageElement.style.fontSize = '14px';
      messageElement.id = 'message-display';
      
      // 移除已存在的消息元素
      const existingMessage = document.getElementById('message-display');
      if (existingMessage) {
        existingMessage.remove();
      }
      
      // 添加新消息元素
      document.body.appendChild(messageElement);
      
      // 3秒后自动移除消息
      setTimeout(() => {
        if (messageElement.parentNode) {
          messageElement.parentNode.removeChild(messageElement);
        }
      }, 3000);
    }
    
    // 清除初始点
    function clearInitialPose() {
      initialPosePosition = null;
      updateInitialPoseMarker();
      document.getElementById('initial-pose-status').textContent = '未设置';
      console.log('初始点已清除');
      showMessage('初始点已清除');
    }
    
    // 更新初始点标记位置
    function updateInitialPoseMarker() {
      const marker = document.getElementById('initial-pose-marker');
      if (!initialPosePosition || !currentMap) {
        marker.style.display = 'none';
        // 清除箭头
        const existingArrow = document.getElementById('initial-pose-arrow');
        if (existingArrow) {
          existingArrow.remove();
        }
        return;
      }
      
      // 考虑地图origin偏移
      const originX = currentMap.info.origin.position.x;
      const originY = currentMap.info.origin.position.y;
      
      // 将世界坐标转换为Canvas坐标（原点左下角）
      const canvasX = (initialPosePosition.x - originX) * scale + offsetX;
      const canvasY = offsetY - (initialPosePosition.y - originY) * scale;
      
      // 检查坐标是否在Canvas范围内
      if (canvasX < 0 || canvasX > canvas.width || canvasY < 0 || canvasY > canvas.height) {
        marker.style.display = 'none';
        // 清除箭头
        const existingArrow = document.getElementById('initial-pose-arrow');
        if (existingArrow) {
          existingArrow.remove();
        }
        return;
      }
      
      marker.style.left = canvasX + 'px';
      marker.style.top = canvasY + 'px';
      marker.style.display = 'block';
      
      // 如果有朝向信息，显示箭头
      if (initialPosePosition.theta !== undefined) {
        // 清除之前的箭头
        const existingArrow = document.getElementById('initial-pose-arrow');
        if (existingArrow) {
          existingArrow.remove();
        }
        
        // 使用SVG创建细长的等腰三角形箭头
        const arrow = document.createElement('div');
        arrow.id = 'initial-pose-arrow';
        arrow.style.position = 'absolute';
        arrow.style.width = '30px';
        arrow.style.height = '30px';
        arrow.style.zIndex = '0';
        arrow.style.left = canvasX + 'px';
        arrow.style.top = canvasY + 'px';
        arrow.style.transform = 'translate(-50%, -50%)'; // 不旋转div，在SVG内部旋转
        
        // 创建SVG箭头
        const svgNS = 'http://www.w3.org/2000/svg';
        const svg = document.createElementNS(svgNS, 'svg');
        svg.setAttribute('width', '30');
        svg.setAttribute('height', '30');
        svg.setAttribute('viewBox', '0 0 30 30');
        
        // 创建三角形路径（尖角朝向右侧，即x轴正方向）
        // 只有3个顶点：尖角在 (25, 15)，底边左端在 (2, 5)，底边右端在 (2, 25)
        const path = document.createElementNS(svgNS, 'path');
        path.setAttribute('d', 'M 25 15 L 2 5 L 2 25 Z'); // 尖角朝右的等腰三角形
        path.setAttribute('fill', '#ff8800');
        path.setAttribute('stroke', '#cc6600');
        path.setAttribute('stroke-width', '1');
        
        // 在SVG内部旋转三角形（SVG y轴向下，地图y轴向上，需要取反）
        const rotationAngle = -initialPosePosition.theta * (180 / Math.PI);
        path.setAttribute('transform', `rotate(${rotationAngle} 15 15)`);
        
        svg.appendChild(path);
        arrow.appendChild(svg);
        
        document.getElementById('map-container').appendChild(arrow);
      }
    }
    
    // 绘制路径规划
    function drawPlanPath() {
      if (!lastPlanPath || !currentMap || lastPlanPath.length === 0) {
        return;
      }
      
      const originX = currentMap.info.origin.position.x;
      const originY = currentMap.info.origin.position.y;
      
      // 设置路径样式
      ctx.strokeStyle = '#00ff00';
      ctx.lineWidth = 2;
      ctx.beginPath();
      
      // 绘制路径
      for (let i = 0; i < lastPlanPath.length; i++) {
        const pose = lastPlanPath[i].pose;
        const worldX = pose.position.x;
        const worldY = pose.position.y;
        
        const canvasX = offsetX + (worldX - originX) * scale;
        const canvasY = offsetY - (worldY - originY) * scale;
        
        if (i === 0) {
          ctx.moveTo(canvasX, canvasY);
        } else {
          ctx.lineTo(canvasX, canvasY);
        }
      }
      
      ctx.stroke();
    }
    
    // 绘制机器人足迹
    function drawRobotFootprint() {
      if (!lastFootprint || !currentMap || lastFootprint.length === 0) {
        return;
      }
      
      const originX = currentMap.info.origin.position.x;
      const originY = currentMap.info.origin.position.y;
      
      // 设置足迹样式
      ctx.strokeStyle = '#00ff00';
      ctx.lineWidth = 2;
      ctx.fillStyle = 'rgba(0, 255, 0, 0.3)';
      
      ctx.beginPath();
      
      // 绘制足迹多边形
      for (let i = 0; i < lastFootprint.length; i++) {
        const point = lastFootprint[i];
        const worldX = point.x;
        const worldY = point.y;
        
        const canvasX = offsetX + (worldX - originX) * scale;
        const canvasY = offsetY - (worldY - originY) * scale;
        
        if (i === 0) {
          ctx.moveTo(canvasX, canvasY);
        } else {
          ctx.lineTo(canvasX, canvasY);
        }
      }
      
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    
    // 绘制激光扫描数据（使用独立的激光Canvas）
    function drawLaserScan() {
      if (!laserScanData || !currentMap || !showLaserScan) {
        return;
      }
      
      // 清空激光Canvas
      laserCtx.clearRect(0, 0, laserCanvas.width, laserCanvas.height);
      
      const { angle_min, angle_max, angle_increment, range_min, range_max, ranges } = laserScanData;
      
      // 考虑地图origin偏移
      const originX = currentMap.info.origin.position.x;
      const originY = currentMap.info.origin.position.y;
      
      // 设置激光扫描点的样式
      laserCtx.fillStyle = '#ff0000';
      laserCtx.globalAlpha = 0.6; // 半透明
      
      // 遍历所有激光扫描点
      for (let i = 0; i < ranges.length; i++) {
        const range = ranges[i];
        
        // 检查距离是否有效
        if (range < range_min || range > range_max || !isFinite(range)) {
          continue;
        }
        
        // 计算激光点的角度
        const angle = angle_min + i * angle_increment;
        
        // 计算激光点在世界坐标系中的位置
        const worldX = robotPosition.x + range * Math.cos(angle + robotPosition.theta);
        const worldY = robotPosition.y + range * Math.sin(angle + robotPosition.theta);
        
        // 转换到Canvas坐标（考虑origin偏移）
        const canvasX = offsetX + (worldX - originX) * scale;
        const canvasY = offsetY - (worldY - originY) * scale;
        
        // 绘制激光点
        laserCtx.beginPath();
        laserCtx.arc(canvasX, canvasY, 2, 0, 2 * Math.PI);
        laserCtx.fill();
      }
      
      // 恢复透明度
      laserCtx.globalAlpha = 1.0;
    }
    
    // 切换激光扫描显示（真正取消/恢复订阅，降低rosbridge CPU）
    function toggleLaserScan(show) {
      showLaserScan = show;
      if (show && scanTopicObj) {
        scanTopicObj.subscribe(); // 恢复订阅
      } else if (!show && scanTopicObj) {
        scanTopicObj.unsubscribe(); // 取消订阅，rosbridge不再序列化scan数据
        lastLaserScanData = null;
        laserScanData = null;
      }
      laserRenderPending = true;
    }

    // 切换 local_costmap 显示（真正取消/恢复订阅，降低rosbridge CPU）
    function toggleLocalCostmap(show) {
      showLocalCostmap = show;
      if (show && costmapTopicObj) {
        costmapTopicObj.subscribe(); // 恢复订阅
      } else if (!show && costmapTopicObj) {
        costmapTopicObj.unsubscribe(); // 取消订阅，rosbridge不再序列化costmap数据
        lastLocalCostmap = null;
      }
      laserRenderPending = true;
    }
    
    // 发布目标点
    function publishGoal(x, y, yaw = 0) {
      if (!window.ros || !currentMap) {
        showMessage('请先确保ROS连接正常且已收到地图数据');
        return;
      }
      
      // 保存目标位置用于显示
      goalPosition = { x: x, y: y, theta: yaw };
      console.log('设置目标位置:', goalPosition);
      
      // 创建目标发布器（如果还没有）
      if (!window.goalPublisher) {
        window.goalPublisher = new ROSLIB.Topic({
          ros: window.ros,
          name: GOAL_TOPIC,
          messageType: "geometry_msgs/PoseStamped"
        });
      }
      
      // 创建目标消息
      const now = Date.now() / 1000.0;
      var goal = new ROSLIB.Message({
        header: {
          stamp: { 
            sec: Math.floor(now), 
            nanosec: Math.floor((now % 1) * 1e9) // 修复：确保nanosec是整数类型
          },
          frame_id: nsFrame('map')
        },
        pose: {
          position: { x: x, y: y, z: 0 },
          orientation: { 
            x: 0, 
            y: 0, 
            z: Math.sin(yaw/2), 
            w: Math.cos(yaw/2) 
          }
        }
      });
      
      // 发布目标
      window.goalPublisher.publish(goal);
      console.log('发布目标点到话题', GOAL_TOPIC, ':', goal);
      
      // 更新目标标记
      updateGoalMarker();
      
      // 显示成功消息
      showMessage(`目标点已设置：(${x.toFixed(2)}, ${y.toFixed(2)})`);
    }
    
    // 清除目标点
    function clearGoal() {
      // 修复：使用更可靠的方法取消导航目标，避免发布(0,0)导致机器人回到原点
      if (!window.ros) {
        alert('请先确保ROS连接正常');
        return;
      }
      
      try {
        console.log('开始清除导航目标...');
        
        // 方法1：发布零速度命令让机器人立即停止（最可靠的方法）
        if (!window.cmdVelPublisher) {
          window.cmdVelPublisher = new ROSLIB.Topic({
            ros: window.ros,
            name: CMD_TOPIC,
            messageType: 'geometry_msgs/Twist'
          });
        }
        
        // 发送零速度命令 - 连续发送多次确保机器人停止
        const stopCmd = new ROSLIB.Message({
          linear: { x: 0, y: 0, z: 0 },
          angular: { x: 0, y: 0, z: 0 }
        });
        
        // 连续发送3次停止命令以确保机器人停止
        for (let i = 0; i < 3; i++) {
          setTimeout(() => {
            window.cmdVelPublisher.publish(stopCmd);
          }, i * 100);
        }
        console.log('已发送停止命令到', CMD_TOPIC);
        
        // 方法2：发布空路径让导航栈停止跟随
        try {
          if (!window.planPublisher) {
            window.planPublisher = new ROSLIB.Topic({
              ros: window.ros,
              name: PLAN_TOPIC,
              messageType: "nav_msgs/Path"
            });
          }
          
          const now = Date.now() / 1000.0;
          const emptyPathMsg = new ROSLIB.Message({
            header: {
              stamp: { 
                sec: Math.floor(now), 
                nanosec: Math.floor((now % 1) * 1e9)
              },
              frame_id: nsFrame('map')
            },
            poses: [] // 空路径
          });
          
          window.planPublisher.publish(emptyPathMsg);
          console.log('已发送空路径');
        } catch (planError) {
          console.warn('路径话题发布失败（这是可选的）:', planError);
        }
        
        // 隐藏目标标记 - 这是关键：不再发布(0,0)作为清除信号
        goalPosition = null;
        updateGoalMarker();
        console.log('目标标记已隐藏，goalPosition 设置为 null');
        
        alert('已取消导航目标并停止机器人');
        console.log('导航目标清除完成 - 机器人现在应该停止在当前位置');
        
      } catch (error) {
        console.error('取消目标时出错:', error);
        alert('取消目标失败，请检查ROS连接');
      }
    }
    
    // 切换位置源
    function changePositionSource(source) {
      positionSource = source;
      // 更新状态显示
      const statusElement = document.getElementById('position-source-status');
      if (source === 'amcl') {
        statusElement.textContent = '当前：使用AMCL定位';
      } else if (source === 'super_lio') {
        statusElement.textContent = '当前：使用super_lio里程计';
      } else if (source === 'pcl_pose') {
        statusElement.textContent = '当前：使用3D定位(PCL)';
      }
      console.log('位置源已切换为:', source);
      // 切换位置源后，可能需要等待新数据到来才能更新显示
    }
    
    // 发送控制模式命令
    function sendCtrlMode(modeValue) {
      if (!ros) {
        console.error('ROS未连接，请先连接ROS Bridge');
        return;
      }
      
      const service = new ROSLIB.Service({
        ros: ros,
        name: '/rkbot/setctrlmode',
        serviceType: 'robot_interface/srv/SetCtrlMode'
      });
      
      const request = new ROSLIB.ServiceRequest({
        mode: { value: modeValue }
      });
      
      service.callService(request, function(result) {
        console.log('控制模式设置成功:', result);
        const modeNames = {0: '趴下', 1: '站立', 2: '半蹲', 61: '退出充电', 62: '进入充电'};
        showMessage(`已设置为${modeNames[modeValue] || ('模式' + modeValue)}模式`);
      }, function(error) {
        console.error('控制模式设置失败:', error);
        showMessage('控制模式设置失败，请检查ROS连接');
      });
    }
    
    // 关闭控制服务
    function stopRobotControl() {
      // 注意：网页无法直接执行sudo命令，这里仅显示提示
      alert('请在终端中执行：sudo systemctl stop robot_control.service');
      console.log('提示用户在终端执行：sudo systemctl stop robot_control.service');
    }
    
    // 启动控制服务
    function startRobotControl() {
      // 注意：网页无法直接执行sudo命令，这里仅显示提示
      alert('请在终端中执行：sudo systemctl start robot_control.service');
      console.log('提示用户在终端执行：sudo systemctl start robot_control.service');
    }
    
    // 发送速度命令
    function sendCmdVel(linear_x, linear_y, linear_z, angular_x, angular_y, angular_z) {
      if (!ros) {
        alert('ROS未连接，请先连接ROS Bridge');
        return;
      }
      
      const cmdVelTopic = new ROSLIB.Topic({
        ros: ros,
        name: CMD_TOPIC,
        messageType: 'geometry_msgs/Twist'
      });
      
      const twistMsg = new ROSLIB.Message({
        linear: {
          x: linear_x,
          y: linear_y,
          z: linear_z
        },
        angular: {
          x: angular_x,
          y: angular_y,
          z: angular_z
        }
      });
      
      cmdVelTopic.publish(twistMsg);
      console.log('发送速度命令:', linear_x, linear_y, angular_z);
    }
    
    // 检查话题并自动切换位置源
    function checkAndSwitchPositionSource(ros) {
      console.log('检查', AMCL_POSE_TOPIC, '话题是否存在...');
      
      // 尝试订阅 AMCL_POSE_TOPIC，如果在3秒内收不到消息，则切换到 super_lio
      let amclReceived = false;
      let checkTimeout = null;
      
      // 创建 AMCL_POSE_TOPIC 订阅
      var amclCheckTopic = new ROSLIB.Topic({
        ros: ros,
        name: AMCL_POSE_TOPIC,
        messageType: 'geometry_msgs/PoseWithCovarianceStamped'
      });
      
      amclCheckTopic.subscribe(function(msg) {
        if (!amclReceived) {
          amclReceived = true;
          console.log('收到', AMCL_POSE_TOPIC, '消息，使用 AMCL 定位');
          
          // 取消订阅检测话题
          amclCheckTopic.unsubscribe();
          if (checkTimeout) {
            clearTimeout(checkTimeout);
          }
        }
      });
      
      console.log('等待', AMCL_POSE_TOPIC, '消息（10秒）...');
      
      // 3秒后如果没有收到消息，切换到 super_lio
      checkTimeout = setTimeout(function() {
        if (!amclReceived) {
          console.log('10秒内未收到', AMCL_POSE_TOPIC, '消息，自动切换到 super_lio 里程计');
          amclCheckTopic.unsubscribe();
          
          // 切换到 super_lio
          changePositionSource('super_lio');
          const selectElement = document.getElementById('position-source-select');
          if (selectElement) {
            selectElement.value = 'super_lio';
          }
          showMessage('未检测到 AMCL，已自动切换到 super_lio 里程计');
        }
      }, 10000);
    }
    
    // 更新地图颜色
    function updateMapColor(colorType, colorValue) {
      mapColors[colorType] = colorValue;
      console.log(`已更新${colorType}颜色为:`, colorValue);
      // 标记缓存无效，下次绘制时会重新生成
      mapCacheValid = false;
      // 重新绘制地图以应用新颜色
      drawMap();
    }
    
    // 页面加载完成后初始化
    window.onload = function() {
      // 初始化变量
      window.settingInitialPose = false;
      
      // 初始化主机名输入框
      initHostnameInput();
      
      // 初始化命名空间输入框
      initNamespaceInput();
      
      initCanvas();
      window.ros = connectROS();
      
      // 窗口大小改变时重新设置Canvas大小
      window.addEventListener('resize', function() {
        const mapContainer = document.getElementById('map-container');
        // 调整地图Canvas
        canvas.width = mapContainer.clientWidth;
        canvas.height = mapContainer.clientHeight;
        // 调整激光Canvas
        laserCanvas.width = mapContainer.clientWidth;
        laserCanvas.height = mapContainer.clientHeight;
        // 确保调整大小后激光Canvas仍然不会拦截鼠标事件
        laserCanvas.style.pointerEvents = 'none';
        // 重绘地图
        drawMap();
      });
    };
