const defaults = { env: 'prod-d2g1hyoq7d00d8caa', service: 'tuzibot-relay', key: '', local: '' }

function valid(config) {
  return typeof config.key === 'string' && config.key.length >= 24 && (
    config.local ? /^http:\/\/(127\.0\.0\.1|localhost):[0-9]+$/.test(config.local)
      : Boolean(config.env && config.service)
  )
}

function request(config, method, path, data) {
  return send(config, method, path, data, false)
}

function exchangePairing(code) {
  if (!/^tuzibot-pair-v1:[A-Za-z0-9_-]{32}$/.test(code)) {
    return Promise.reject(new Error('请扫描电脑上显示的兔车绑定码'))
  }
  return send(defaults, 'POST', '/v1/pair/exchange', { code }, true)
}

function send(config, method, path, data, pairing) {
  return new Promise((resolve, reject) => {
    if (!pairing && !valid(config)) {
      reject(new Error('先填写连接信息'))
      return
    }
    const options = {
      method, data,
      header: {
        'content-type': 'application/json',
        ...(config.key ? { 'X-Tuzibot-Operator': config.key } : {}),
      },
      success(response) {
        if (response.statusCode === 200 && response.data) {
          resolve(response.data)
        } else {
          reject(new Error((response.data && response.data.error) || '服务返回异常'))
        }
      },
      fail(error) { reject(new Error(error.errMsg || '网络连接失败')) }
    }
    if (config.local) {
      wx.request({ ...options, url: config.local + path, timeout: 1700 })
    } else {
      wx.cloud.callContainer({
        ...options,
        config: { env: config.env },
        path,
        header: { ...options.header, 'X-WX-SERVICE': config.service }
      })
    }
  })
}

module.exports = { defaults, valid, request, exchangePairing }
