pipeline {
    agent any

    stages {
        stage('Checkout') {
            steps {
                checkout scm
            }
        }

        stage('Build All') {
            parallel {
                stage('Chassis') {
                    steps {
                        sh '''
                            cd chassis
                            mkdir -p build && cd build
                            cmake ..
                            make -j$(nproc)
                        '''
                    }
                }
                stage('Gimbal') {
                    steps {
                        sh '''
                            cd gimbal
                            mkdir -p build && cd build
                            cmake ..
                            make -j$(nproc)
                        '''
                    }
                }
            }
        }
    }

    post {
        success {
            echo '✅ 全部编译成功！'
        }
        failure {
            echo '❌ 编译失败！'
        }
        always {
            cleanWs()
        }
    }
}
